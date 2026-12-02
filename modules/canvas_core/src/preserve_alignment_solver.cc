#include "canvas/core/preserve_alignment_solver.h"

#include <cmath>
#include <queue>
#include <unordered_map>

#include "canvas/core/canvas_geometry_core.h"

namespace canvas::core {
namespace {

const localroute::Pin* FindPin(const localroute::Block& b, localroute::Id pid) {
  for (const localroute::Pin& p : b.pins) {
    if (p.id == pid) {
      return &p;
    }
  }
  return nullptr;
}

bool IsPhysicalEntity(const CanvasModel& model, localroute::Id block_id,
                      const CanvasSignalState* sig = nullptr) {
  if (sig && (sig->type == SignalType::kPhysical ||
              sig->domain != PhysicalDomain::kNone)) {
    return true;
  }
  const CanvasBlockState* vis = model.FindBlock(block_id);
  return vis && vis->domain != PhysicalDomain::kNone;
}

int CountSourceFanoutLocal(
    const std::unordered_map<localroute::Id, localroute::Conn>& conns,
    const std::unordered_map<localroute::Id, std::vector<const localroute::Conn*>>&
        fallback_adj,
    const PreserveAlignmentSolver::AdjacencyLookup& adj_lookup,
    localroute::Id src_block, localroute::Id src_pin) {
  int count = 0;
  if (adj_lookup) {
    for (localroute::Id cid : adj_lookup(src_block)) {
      const auto cit = conns.find(cid);
      if (cit != conns.end() && cit->second.src == src_block &&
          cit->second.sp == src_pin) {
        ++count;
        if (count > 1) {
          return count;
        }
      }
    }
    return count;
  }
  const auto it = fallback_adj.find(src_block);
  if (it == fallback_adj.end()) {
    return 0;
  }
  for (const localroute::Conn* c : it->second) {
    if (c && c->src == src_block && c->sp == src_pin) {
      ++count;
      if (count > 1) {
        return count;
      }
    }
  }
  return count;
}

void RunBfs(
    const std::vector<std::pair<localroute::Id, std::pair<bool, int>>>& seeds,
    const std::unordered_map<localroute::Id, localroute::Block>& blocks,
    const std::unordered_map<localroute::Id, localroute::Conn>& conns,
    const std::unordered_map<localroute::Id, localroute::Route>& routes,
    const CanvasModel& model,
    const std::unordered_set<localroute::Id>& excluded_ids,
    const PreserveAlignmentConfig& cfg,
    const PreserveAlignmentSolver::AdjacencyLookup& adj_lookup,
    PreserveAlignmentChain* chain) {
  if (!chain || !cfg.enabled) {
    return;
  }
  struct Node {
    localroute::Id block_id = 0;
    int depth = 0;
    bool has_axis_constraint = false;
    bool follow_y_axis = true;
  };

  std::unordered_map<localroute::Id, std::vector<const localroute::Conn*>>
      fallback_adj;
  if (!adj_lookup) {
    for (const auto& kv : conns) {
      fallback_adj[kv.second.src].push_back(&kv.second);
      if (kv.second.dst != kv.second.src) {
        fallback_adj[kv.second.dst].push_back(&kv.second);
      }
    }
  }

  std::queue<Node> q;
  for (const auto& seed : seeds) {
    q.push({seed.first, seed.second.second, seed.second.second > 0,
            seed.second.first});
  }

  const double tol = std::max(0.1, cfg.collinear_tol_world);
  std::vector<const localroute::Conn*> cur_adj;
  while (!q.empty()) {
    const Node cur = q.front();
    q.pop();
    if (cur.depth >= cfg.max_chain_depth) {
      continue;
    }
    const auto cur_bit = blocks.find(cur.block_id);
    if (cur_bit == blocks.end()) {
      continue;
    }
    const localroute::Block& cur_blk = cur_bit->second;
    if (IsPhysicalEntity(model, cur.block_id)) {
      continue;
    }

    const std::vector<const localroute::Conn*>* adj_list = nullptr;
    if (adj_lookup) {
      cur_adj.clear();
      for (localroute::Id cid : adj_lookup(cur.block_id)) {
        const auto cit = conns.find(cid);
        if (cit != conns.end()) {
          cur_adj.push_back(&cit->second);
        }
      }
      adj_list = &cur_adj;
    } else {
      const auto adj_it = fallback_adj.find(cur.block_id);
      if (adj_it == fallback_adj.end()) {
        continue;
      }
      adj_list = &adj_it->second;
    }

    for (const localroute::Conn* c : *adj_list) {
      if (!c || c->src == c->dst) {
        continue;
      }
      const CanvasSignalState* sig = model.FindSignal(c->id);
      if (IsPhysicalEntity(model, c->src, sig) ||
          IsPhysicalEntity(model, c->dst, sig)) {
        continue;
      }
      if (CountSourceFanoutLocal(conns, fallback_adj, adj_lookup, c->src,
                                 c->sp) > 1) {
        continue;
      }

      const bool is_src = (c->src == cur.block_id);
      const localroute::Id peer_id = is_src ? c->dst : c->src;
      if (excluded_ids.count(peer_id) != 0 ||
          chain->initial_peer_rects.count(peer_id) != 0) {
        continue;
      }
      const auto pit = blocks.find(peer_id);
      if (pit == blocks.end()) {
        continue;
      }
      const localroute::Block& peer = pit->second;
      if (peer.pins.empty() || peer.pins.size() > 2) {
        continue;
      }

      const localroute::Pin* cur_pin =
          FindPin(cur_blk, is_src ? c->sp : c->dp);
      const localroute::Pin* peer_pin = FindPin(peer, is_src ? c->dp : c->sp);
      if (!cur_pin || !peer_pin) {
        continue;
      }

      const auto rit = routes.find(c->id);
      if (rit == routes.end() || rit->second.points.size() < 2) {
        continue;
      }
      const localroute::Point p_cur = PinPos(cur_blk, is_src ? c->sp : c->dp);
      const localroute::Point p_peer = PinPos(peer, is_src ? c->dp : c->sp);
      const bool horiz_pins =
          ((cur_pin->dirs & (localroute::kLeft | localroute::kRight)) != 0) &&
          ((peer_pin->dirs & (localroute::kLeft | localroute::kRight)) != 0);
      const bool vert_pins =
          ((cur_pin->dirs & (localroute::kUp | localroute::kDown)) != 0) &&
          ((peer_pin->dirs & (localroute::kUp | localroute::kDown)) != 0);
      const bool straight_h =
          horiz_pins && std::abs(p_cur.y - p_peer.y) <= tol;
      const bool straight_v =
          vert_pins && std::abs(p_cur.x - p_peer.x) <= tol;
      if (!straight_h && !straight_v) {
        continue;
      }
      const bool this_follow_y = straight_h;
      if (cur.has_axis_constraint && cur.follow_y_axis != this_follow_y) {
        continue;
      }

      bool collinear = true;
      for (const localroute::Point& pt : rit->second.points) {
        if (straight_h && std::abs(pt.y - p_cur.y) > tol) {
          collinear = false;
          break;
        }
        if (straight_v && std::abs(pt.x - p_cur.x) > tol) {
          collinear = false;
          break;
        }
      }
      if (!collinear) {
        continue;
      }

      chain->initial_peer_rects.emplace(peer_id, peer.rect);
      chain->chain_conns.insert(c->id);
      chain->topo_order.push_back(peer_id);
      chain->follow_y_axis[peer_id] = this_follow_y;
      q.push({peer_id, cur.depth + 1, true, this_follow_y});
    }
  }
}

}  // namespace

PreserveAlignmentChain PreserveAlignmentSolver::ComputeChain(
    localroute::Id primary_id,
    const std::unordered_map<localroute::Id, localroute::Block>& blocks,
    const std::unordered_map<localroute::Id, localroute::Conn>& conns,
    const std::unordered_map<localroute::Id, localroute::Route>& routes,
    const CanvasModel& model,
    const std::unordered_set<localroute::Id>& excluded_ids,
    const PreserveAlignmentConfig& cfg, AdjacencyLookup adj_lookup) {
  PreserveAlignmentChain chain;
  if (!cfg.enabled || cfg.max_chain_depth <= 0) {
    return chain;
  }
  const auto bit = blocks.find(primary_id);
  if (bit == blocks.end() || bit->second.pins.size() < 3) {
    return chain;
  }
  std::unordered_set<localroute::Id> full_excl = excluded_ids;
  full_excl.insert(primary_id);
  RunBfs({{primary_id, {true, 0}}}, blocks, conns, routes, model, full_excl, cfg,
         adj_lookup, &chain);
  return chain;
}

void PreserveAlignmentSolver::ExpandFromPeer(
    localroute::Id seed_peer_id, bool horizontal_axis, int start_depth,
    const std::unordered_map<localroute::Id, localroute::Block>& blocks,
    const std::unordered_map<localroute::Id, localroute::Conn>& conns,
    const std::unordered_map<localroute::Id, localroute::Route>& routes,
    const CanvasModel& model,
    const std::unordered_set<localroute::Id>& excluded_ids,
    const PreserveAlignmentConfig& cfg, PreserveAlignmentChain* chain,
    AdjacencyLookup adj_lookup) {
  if (!chain || !cfg.enabled || start_depth >= cfg.max_chain_depth) {
    return;
  }
  RunBfs({{seed_peer_id, {horizontal_axis, start_depth}}}, blocks, conns, routes,
         model, excluded_ids, cfg, adj_lookup, chain);
}

std::vector<std::pair<localroute::Id, localroute::Rect>>
PreserveAlignmentSolver::ComputeMoves(double dx, double dy,
                                      const PreserveAlignmentChain& chain) {
  std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
  moves.reserve(chain.topo_order.size());
  for (localroute::Id peer_id : chain.topo_order) {
    const auto rit = chain.initial_peer_rects.find(peer_id);
    if (rit == chain.initial_peer_rects.end()) {
      continue;
    }
    const auto ait = chain.follow_y_axis.find(peer_id);
    const bool follow_y = (ait == chain.follow_y_axis.end()) ? true : ait->second;
    const double pdx = follow_y ? 0.0 : dx;
    const double pdy = follow_y ? dy : 0.0;
    const localroute::Rect& ir = rit->second;
    moves.emplace_back(peer_id, localroute::Rect{ir.l + pdx, ir.t + pdy,
                                                 ir.r + pdx, ir.b + pdy});
  }
  return moves;
}

}  // namespace canvas::core
