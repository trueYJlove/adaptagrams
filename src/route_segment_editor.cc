// Interactive orthogonal route segment dragging (MoveRouteSegment) with
// endpoint-leg preservation, obstacle validation, and shared-trunk sync.
// See docs/guide/05_routing_astar_solver.md

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "geometry_utils.h"
#include "localroute/local_orthogonal_router.h"

namespace localroute {

// 手动拖动线段入口：
// 1) 下标访问前依次校验有限坐标(5e7)、非 kPending 且点数>=2、seg_index 防回绕；
// 2) 同步平移同源兄弟的共线共享主干以维持焊点；
// 3) 绝不触发 ChannelNudger，保证周边非关联连线零扰动。
bool LocalOrthogonalRouter::MoveRouteSegment(Id conn_id, std::size_t seg_index,
                                             double new_coord,
                                             std::vector<Id>* changed_out) {
  if (!std::isfinite(new_coord) || std::abs(new_coord) > kMaxWorldCoord) {
    return false;
  }
  const auto cit = conns_.find(conn_id);
  const auto rit = routes_.find(conn_id);
  if (cit == conns_.end() || rit == routes_.end() ||
      rit->second.status == Status::kPending || rit->second.points.size() < 2) {
    return false;
  }
  const Conn base_conn = cit->second;
  const std::vector<Point>& base_pts = rit->second.points;
  if (seg_index >= base_pts.size() - 1) {
    return false;
  }
  const Point base_u = base_pts[seg_index];
  const Point base_v = base_pts[seg_index + 1];
  const unsigned base_dir = OrthoDir(base_u, base_v);
  if (!base_dir) {
    return false;
  }
  const bool base_is_vert = (base_dir & (kUp | kDown)) != 0;
  auto drag_coord = [](Point pt, bool vert) { return vert ? pt.x : pt.y; };
  auto along_coord = [](Point pt, bool vert) { return vert ? pt.y : pt.x; };
  const double old_coord = drag_coord(base_u, base_is_vert);
  const double base_k0 = std::min(along_coord(base_u, base_is_vert),
                                  along_coord(base_v, base_is_vert));
  const double base_k1 = std::max(along_coord(base_u, base_is_vert),
                                  along_coord(base_v, base_is_vert));
  const double base_split_coord = 0.5 * (base_k0 + base_k1);
  enum class EndKind { kNotEnd, kFirstSeg, kLastSeg };
  auto classify_end = [](std::size_t idx, std::size_t pts_size) {
    if (pts_size <= 2) {
      return EndKind::kNotEnd;
    }
    if (idx == 0) {
      return EndKind::kFirstSeg;
    }
    if (idx + 2 == pts_size) {
      return EndKind::kLastSeg;
    }
    return EndKind::kNotEnd;
  };
  const EndKind base_end_kind = classify_end(seg_index, base_pts.size());

  // Collect same-(src, sp) fan-out siblings sharing a collinear overlapping
  // segment so shared trunks move together and keep solder joints intact.
  struct SiblingSeg {
    Id cid = 0;
    std::size_t seg_idx = 0;
    EndKind end_kind = EndKind::kNotEnd;
    double ov_k0 = 0.0;
    double ov_k1 = 0.0;
  };
  std::vector<SiblingSeg> siblings;
  if (const auto ait = adjacent_.find(base_conn.src); ait != adjacent_.end()) {
    for (Id sib_id : ait->second) {
      if (sib_id == conn_id) {
        continue;
      }
      const auto scit = conns_.find(sib_id);
      const auto srit = routes_.find(sib_id);
      if (scit == conns_.end() || srit == routes_.end() ||
          scit->second.src != base_conn.src ||
          scit->second.sp != base_conn.sp ||
          srit->second.status == Status::kPending ||
          srit->second.points.size() < 2) {
        continue;
      }
      const auto& spts = srit->second.points;
      bool found_seg = false;
      std::size_t best_j = 0;
      bool best_mid = false;
      double best_ov = 0.0;
      double best_ov_k0 = 0.0;
      double best_ov_k1 = 0.0;
      for (std::size_t j = 0; j + 1 < spts.size(); ++j) {
        const unsigned sdir = OrthoDir(spts[j], spts[j + 1]);
        if (!sdir) {
          continue;
        }
        const bool s_vert = (sdir & (kUp | kDown)) != 0;
        if (s_vert != base_is_vert) {
          continue;
        }
        const double sc = drag_coord(spts[j], s_vert);
        if (std::abs(sc - old_coord) > 1e-3) {
          continue;
        }
        const double sk0 = std::min(along_coord(spts[j], s_vert),
                                    along_coord(spts[j + 1], s_vert));
        const double sk1 = std::max(along_coord(spts[j], s_vert),
                                    along_coord(spts[j + 1], s_vert));
        const double ov_k0 = std::max(base_k0, sk0);
        const double ov_k1 = std::min(base_k1, sk1);
        const double ov = ov_k1 - ov_k0;
        if (ov > 1e-3) {
          const bool is_mid =
              (spts.size() >= 4 && j >= 1 && j + 2 < spts.size());
          if (!found_seg || (is_mid && !best_mid) ||
              (is_mid == best_mid && ov > best_ov)) {
            found_seg = true;
            best_j = j;
            best_mid = is_mid;
            best_ov = ov;
            best_ov_k0 = ov_k0;
            best_ov_k1 = ov_k1;
          }
        }
      }
      if (found_seg) {
        siblings.push_back({sib_id, best_j, classify_end(best_j, spts.size()),
                            best_ov_k0, best_ov_k1});
      }
    }
  }

  auto apply_move_one = [&](Id target_cid, std::size_t target_seg_idx,
                            bool has_split_override,
                            double split_override) -> bool {
    const auto t_cit = conns_.find(target_cid);
    const auto t_rit = routes_.find(target_cid);
    if (t_cit == conns_.end() || t_rit == routes_.end() ||
        t_rit->second.points.size() < 2) {
      return false;
    }
    const Conn& conn = t_cit->second;
    const auto& src = blocks_.at(conn.src);
    const auto& dst = blocks_.at(conn.dst);
    const Pin sp = FindPinOrThrow(src, conn.sp);
    const Pin dp = FindPinOrThrow(dst, conn.dp);
    const Point a = PinPosition(src.rect, sp);
    const Point b = PinPosition(dst.rect, dp);
    const std::vector<Point>& old_pts = t_rit->second.points;
    if (target_seg_idx + 1 >= old_pts.size()) {
      return false;
    }
    const Point u = old_pts[target_seg_idx];
    const Point v = old_pts[target_seg_idx + 1];
    const unsigned dir = OrthoDir(u, v);
    if (!dir) {
      return false;
    }
    const bool is_vert = (dir & (kUp | kDown)) != 0;
    auto make_pt = [is_vert](double d, double k) -> Point {
      return is_vert ? Point{d, k} : Point{k, d};
    };
    std::vector<Point> cand;

    // 区分三种拖拽形态：中间段平移、2 点直连（须校验出线掩码）、首/末段插折点。
    if (old_pts.size() >= 4 && target_seg_idx >= 1 &&
        target_seg_idx + 2 < old_pts.size()) {
      cand = old_pts;
      cand[target_seg_idx] =
          make_pt(new_coord, along_coord(cand[target_seg_idx], is_vert));
      cand[target_seg_idx + 1] =
          make_pt(new_coord, along_coord(cand[target_seg_idx + 1], is_vert));
    } else if (old_pts.size() == 2) {
      const double a_drag = drag_coord(a, is_vert);
      const double a_along = along_coord(a, is_vert);
      const double b_drag = drag_coord(b, is_vert);
      const double b_along = along_coord(b, is_vert);
      if (std::abs(new_coord - a_drag) <= 1e-6) {
        cand = {a, b};
      } else {
        const unsigned pos_drag_dir = is_vert ? kRight : kDown;
        const unsigned neg_drag_dir = is_vert ? kLeft : kUp;
        const unsigned pos_along_dir = is_vert ? kDown : kRight;
        const unsigned neg_along_dir = is_vert ? kUp : kLeft;
        const unsigned need_dir =
            (new_coord > a_drag) ? pos_drag_dir : neg_drag_dir;
        if ((sp.dirs & need_dir) && (dp.dirs & need_dir)) {
          cand = {a, make_pt(new_coord, a_along), make_pt(new_coord, b_along),
                  b};
        } else {
          const double span = std::abs(b_along - a_along);
          double k_exit = a_along;
          double k_enter = b_along;
          if (b_along > a_along + 4.0 && (sp.dirs & pos_along_dir) &&
              (dp.dirs & neg_along_dir)) {
            const double stub = std::min(20.0, std::max(2.0, span * 0.25));
            k_exit = a_along + stub;
            k_enter = b_along - stub;
          } else if (a_along > b_along + 4.0 && (sp.dirs & neg_along_dir) &&
                     (dp.dirs & pos_along_dir)) {
            const double stub = std::min(20.0, std::max(2.0, span * 0.25));
            k_exit = a_along - stub;
            k_enter = b_along + stub;
          } else {
            const double stub = std::max(cfg_.buffer + 4.0, 12.0);
            k_exit = a_along +
                     ((sp.dirs & neg_along_dir) && !(sp.dirs & pos_along_dir)
                          ? -stub
                          : stub);
            k_enter = b_along +
                      ((dp.dirs & pos_along_dir) && !(dp.dirs & neg_along_dir)
                           ? stub
                           : -stub);
          }
          cand = {a,
                  make_pt(a_drag, k_exit),
                  make_pt(new_coord, k_exit),
                  make_pt(new_coord, k_enter),
                  make_pt(b_drag, k_enter),
                  b};
        }
      }
    } else if (target_seg_idx == 0) {
      cand.push_back(old_pts.front());
      const double split_k =
          has_split_override
              ? split_override
              : 0.5 * (along_coord(u, is_vert) + along_coord(v, is_vert));
      cand.push_back(make_pt(drag_coord(u, is_vert), split_k));
      cand.push_back(make_pt(new_coord, split_k));
      cand.push_back(make_pt(new_coord, along_coord(v, is_vert)));
      for (std::size_t k = 2; k < old_pts.size(); ++k) {
        cand.push_back(old_pts[k]);
      }
    } else {
      for (std::size_t k = 0; k + 2 < old_pts.size(); ++k) {
        cand.push_back(old_pts[k]);
      }
      const double split_k =
          has_split_override
              ? split_override
              : 0.5 * (along_coord(u, is_vert) + along_coord(v, is_vert));
      cand.push_back(make_pt(new_coord, along_coord(u, is_vert)));
      cand.push_back(make_pt(new_coord, split_k));
      cand.push_back(make_pt(drag_coord(v, is_vert), split_k));
      cand.push_back(old_pts.back());
    }

    cand = SimplifyOrtho(std::move(cand));
    if (cand.size() < 2) {
      return false;
    }
    for (std::size_t j = 1; j < cand.size(); ++j) {
      if (!OrthoDir(cand[j - 1], cand[j])) {
        return false;
      }
    }

    Route updated = t_rit->second;
    updated.method = RouteMethod::kReuse;
    updated.user_modified = true;
    updated.outcome = Outcome::kNone;
    std::vector<Point> validated = cand;
    const bool was_tight = tight_nudged_conns_.count(target_cid) > 0;
    bool keep_tight = false;
    if (ValidateAndSimplifyRoute(conn, &validated)) {
      updated.points = std::move(validated);
      updated.status = Status::kValid;
    } else if (was_tight && ((validated = cand),
                             ValidateAndSimplifyRoute(conn, &validated,
                                                      cfg_.tight_clearance))) {
      updated.points = std::move(validated);
      updated.status = Status::kValid;
      keep_tight = true;
    } else {
      updated.points = std::move(cand);
      updated.status = Status::kDisplayOnly;
    }
    Publish(target_cid, std::move(updated), keep_tight);
    return true;
  };

  if (!apply_move_one(conn_id, seg_index, false, 0.0)) {
    return false;
  }
  if (changed_out) {
    changed_out->clear();
    changed_out->push_back(conn_id);
  }
  for (const SiblingSeg& sib : siblings) {
    // 仅当起止都是同侧端部且重叠段有效时，才将分叉点钳制在共享重叠区内联动。
    const bool share_split = (base_end_kind != EndKind::kNotEnd) &&
                             (base_end_kind == sib.end_kind) &&
                             (sib.ov_k1 > sib.ov_k0 + 1e-3);
    double clamped_split = base_split_coord;
    if (share_split) {
      const double margin = std::min(1.0, 0.25 * (sib.ov_k1 - sib.ov_k0));
      clamped_split =
          std::clamp(base_split_coord, sib.ov_k0 + margin, sib.ov_k1 - margin);
    }
    if (apply_move_one(sib.cid, sib.seg_idx, share_split, clamped_split) &&
        changed_out) {
      changed_out->push_back(sib.cid);
    }
  }
  return true;
}

}  // namespace localroute
