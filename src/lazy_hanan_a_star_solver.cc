// Lazy Hanan-grid A* orthogonal route solver with thread-local workspace reuse,
// stub/pin clearance handling, and multi-pass search fallback.
// See docs/guide/05_routing_astar_solver.md

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include "geometry_utils.h"
#include "localroute/local_route_solver.h"

namespace localroute {
namespace {

using Clock = std::chrono::steady_clock;

// Non-overlapping intervals, including early exits and repeated attempts.
// Do not read the clock on the normal (unprofiled) routing path.
class SolveTimer {
 public:
  explicit SolveTimer(Profile* profile)
      : profile_(profile),
        start_(profile ? Clock::now() : Clock::time_point{}) {}
  ~SolveTimer() { Begin(nullptr); }

  void Begin(double Profile::*next) {
    if (!profile_) {
      return;
    }
    const auto now = Clock::now();
    profile_->*field_ +=
        std::chrono::duration<double, std::milli>(now - start_).count();
    field_ = next;
    start_ = now;
  }

 private:
  Profile* profile_;
  Clock::time_point start_;
  double Profile::*field_ = &Profile::setup_ms;
};

constexpr std::uint8_t kBlkOther = 1;
constexpr std::uint8_t kBlkSrc = 2;
constexpr std::uint8_t kBlkDst = 4;
constexpr std::uint8_t kBlkAny = kBlkOther | kBlkSrc | kBlkDst;
constexpr std::uint8_t kEdgeBorder = 8;
constexpr std::uint8_t kEdgeWireOccupied = 16;
constexpr std::uint8_t kEdgePinStub = 32;

constexpr int kDirDx[4] = {0, 0, -1, 1};
constexpr int kDirDy[4] = {-1, 1, 0, 0};
constexpr unsigned kDirMask[4] = {kUp, kDown, kLeft, kRight};
constexpr int kOppIdx[4] = {1, 0, 3, 2};

const Pin* FindPin(const Block& b, Id id) { return FindPinPtr(b, id); }

constexpr double kCoordDedupEps = 1e-9;

void DedupPreservePins(std::vector<double>* v, double pin_a, double pin_b) {
  std::sort(v->begin(), v->end());
  if (v->empty()) {
    return;
  }
  constexpr double kEps = kCoordDedupEps;
  size_t write = 0;
  for (size_t i = 0; i < v->size(); ++i) {
    const double x = (*v)[i];
    if (write == 0) {
      (*v)[write++] = x;
      continue;
    }
    double& prev = (*v)[write - 1];
    if (std::abs(x - prev) <= kEps) {
      const bool x_is_pin = (x == pin_a || x == pin_b);
      const bool prev_is_pin = (prev == pin_a || prev == pin_b);
      if (x_is_pin && !prev_is_pin) {
        prev = x;
      } else if (x_is_pin && prev_is_pin && x != prev) {
        (*v)[write++] = x;
      }
    } else {
      (*v)[write++] = x;
    }
  }
  v->resize(write);
}

void InjectChannelMidlines(std::vector<double>* v, double buffer) {
  if (v->size() >= 200 || v->size() < 2) {
    return;
  }
  const double min_gap = std::max(buffer * 2.5, 16.0);
  constexpr size_t kMaxCoords = 240;
  std::vector<std::pair<double, double>> gaps;
  gaps.reserve(v->size());
  for (size_t i = 0; i + 1 < v->size(); ++i) {
    const double w = (*v)[i + 1] - (*v)[i];
    if (w > min_gap) {
      gaps.emplace_back(w, 0.5 * ((*v)[i] + (*v)[i + 1]));
    }
  }
  if (gaps.empty()) {
    return;
  }
  const size_t budget = kMaxCoords - v->size();
  if (gaps.size() > budget) {
    std::nth_element(
        gaps.begin(), gaps.begin() + static_cast<std::ptrdiff_t>(budget),
        gaps.end(),
        [](const auto& a, const auto& b) { return a.first > b.first; });
    gaps.resize(budget);
  }
  for (const auto& g : gaps) {
    v->push_back(g.second);
  }
  std::sort(v->begin(), v->end());
}

int FindCoordIndex(const std::vector<double>& v, double target) {
  const auto it = std::lower_bound(v.begin(), v.end(), target);
  if (it != v.end() && *it == target) {
    return static_cast<int>(it - v.begin());
  }
  const bool prev_ok =
      (it != v.begin() && std::abs(*(it - 1) - target) <= kCoordDedupEps);
  const bool curr_ok =
      (it != v.end() && std::abs(*it - target) <= kCoordDedupEps);
  if (prev_ok && curr_ok) {
    return std::abs(*(it - 1) - target) <= std::abs(*it - target)
               ? static_cast<int>((it - 1) - v.begin())
               : static_cast<int>(it - v.begin());
  }
  if (prev_ok) {
    return static_cast<int>((it - 1) - v.begin());
  }
  if (curr_ok) {
    return static_cast<int>(it - v.begin());
  }
  return -1;
}

int MinBendsToEnterRight(double dx, double dy, int cur_dir) {
  if (cur_dir == 3) {
    if (dx > 0.0) {
      return dy == 0.0 ? 0 : 2;
    }
    return 4;
  }
  if (cur_dir == 2) {
    return dy == 0.0 ? 4 : 2;
  }
  const bool y_ok =
      (dy == 0.0) || (dy > 0.0 && cur_dir == 1) || (dy < 0.0 && cur_dir == 0);
  return (dx > 0.0 && y_ok) ? 1 : 3;
}

int MinRemainingBends(double x, double y, Point b, int dir_idx,
                      unsigned dp_dirs) {
  const double dx = b.x - x;
  const double dy = b.y - y;
  if (dx == 0.0 && dy == 0.0) {
    return 0;
  }
  // Rotate frame so each allowed entry direction maps to +X (Right = 3).
  int best = 4;
  for (int d_out = 0; d_out < 4; ++d_out) {
    if ((kDirMask[d_out] & dp_dirs) == 0) {
      continue;
    }
    const int d_enter = kOppIdx[d_out];
    int bends = 4;
    if (d_enter == 3) {
      bends = MinBendsToEnterRight(dx, dy, dir_idx);
    } else if (d_enter == 2) {
      bends = MinBendsToEnterRight(-dx, -dy, kOppIdx[dir_idx]);
    } else if (d_enter == 1) {
      constexpr int kRotCw[4] = {2, 3, 1, 0};
      bends = MinBendsToEnterRight(dy, -dx, kRotCw[dir_idx]);
    } else {
      constexpr int kRotCcw[4] = {3, 2, 0, 1};
      bends = MinBendsToEnterRight(-dy, dx, kRotCcw[dir_idx]);
    }
    if (bends < best) {
      best = bends;
    }
  }
  return best;
}

struct HeapNode {
  double f = 0.0;
  double g = 0.0;
  std::int32_t state = 0;
};

struct HeapCmp {
  bool operator()(const HeapNode& a, const HeapNode& b) const {
    if (a.f != b.f) {
      return a.f > b.f;
    }
    // Break exact f-ties toward goal (larger g implies smaller h).
    return a.g < b.g;
  }
};

struct EntryTarget {
  int ix = 0;
  int iy = 0;
  int d_enter_idx = 0;
  int d_out_idx = 0;
  double base_cost = 0.0;
  double wire_penalty = 0.0;
};

struct SolverWorkspace {
  std::vector<double> xs;
  std::vector<double> ys;
  std::vector<std::uint8_t> edge_h;
  std::vector<std::uint8_t> edge_v;
  std::vector<double> g_cost;
  std::vector<std::int32_t> parent;
  std::vector<std::uint32_t> visited_stamp;
  std::vector<std::uint32_t> closed_stamp;
  std::vector<HeapNode> heap;
  std::vector<Point> raw_pts;
  std::uint32_t run_stamp = 1;

  void PrepareStates(size_t num_states) {
    if (g_cost.size() < num_states) {
      g_cost.resize(num_states);
      parent.resize(num_states);
      visited_stamp.resize(num_states, 0);
      closed_stamp.resize(num_states, 0);
    }
    if (run_stamp == std::numeric_limits<std::uint32_t>::max()) {
      std::fill(visited_stamp.begin(), visited_stamp.end(), 0);
      std::fill(closed_stamp.begin(), closed_stamp.end(), 0);
      run_stamp = 1;
    } else {
      ++run_stamp;
    }
    heap.clear();
  }
};

class LazyHananAStarSolverImpl final : public LocalRouteSolver {
 public:
  const char* name() const override { return "LazyHananAStarSolver"; }

  std::vector<Point> Solve(const Request& q) const override {
    SolveTimer timer(q.profile);

    const Block* src = nullptr;
    const Block* dst = nullptr;
    for (const Block* b_obs : q.obstacles) {
      if (b_obs->id == q.conn.src) {
        src = b_obs;
      }
      if (b_obs->id == q.conn.dst) {
        dst = b_obs;
      }
    }
    if (!src || !dst) {
      return {};
    }
    const Pin* sp = FindPin(*src, q.conn.sp);
    const Pin* dp = FindPin(*dst, q.conn.dp);
    if (!sp || !dp) {
      return {};
    }

    const Point a = PinPosition(src->rect, *sp);
    const Point b = PinPosition(dst->rect, *dp);
    if (a == b) {
      return {};
    }

    double src_buf = q.cfg.buffer;
    double dst_buf = q.cfg.buffer;
    for (const Block* b_obs : q.obstacles) {
      if (b_obs->id == q.conn.src || b_obs->id == q.conn.dst) {
        continue;
      }
      if (!b_obs->rect.Inside(a)) {
        const double ga = RectPointGap(b_obs->rect, a);
        if (ga < 2.0 * q.cfg.buffer) {
          src_buf = std::min(src_buf, PinchedBuffer(ga, q.cfg.buffer));
        }
      }
      if (!b_obs->rect.Inside(b)) {
        const double gb = RectPointGap(b_obs->rect, b);
        if (gb < 2.0 * q.cfg.buffer) {
          dst_buf = std::min(dst_buf, PinchedBuffer(gb, q.cfg.buffer));
        }
      }
    }
    const FacingTerminalTuning tuning = ComputeFacingTerminalTuning(
        q.cfg, q.conn.src, src->rect, sp->dirs, q.conn.dst, dst->rect, dp->dirs,
        src_buf, dst_buf);
    src_buf = tuning.src_buf;
    dst_buf = tuning.dst_buf;
    const double eff_min_dst_stub = tuning.eff_min_dst_stub;
    const Rect aa = src->rect.Pad(src_buf);
    const Rect bb = dst->rect.Pad(dst_buf);

    timer.Begin(&Profile::graph_ms);
    auto obs_rect = [&](const Block* b_obs) {
      if (b_obs->id == q.conn.src) {
        return aa;
      }
      if (b_obs->id == q.conn.dst) {
        return bb;
      }
      return b_obs->rect.Pad(StubAwareObstacleBuffer(
          b_obs->rect, a, b, dp->dirs, q.cfg.buffer, eff_min_dst_stub));
    };

    const bool check_wires =
        q.occupied_wires && !q.occupied_wires->empty() &&
        (q.cfg.wire_overlap_penalty > 0.0 || q.occupied_hard);
    const double wire_match_eps =
        std::min(kMaxWireMatchEps, q.cfg.nudge_distance * kWireMatchNudgeRatio);

    if (a.x == b.x || a.y == b.y) {
      const unsigned d = OrthoDir(a, b);
      const int d_idx = (d == kUp ? 0 : d == kDown ? 1 : d == kLeft ? 2 : 3);
      const unsigned d_opp = kDirMask[kOppIdx[d_idx]];
      if ((d & sp->dirs) && (d_opp & dp->dirs)) {
        bool ok = !aa.Inside(b) &&
                  (src->rect.Inside(a) || !Crosses(a, b, src->rect)) &&
                  !bb.Inside(a) &&
                  (dst->rect.Inside(b) || !Crosses(b, a, dst->rect));
        if (ok) {
          for (const Block* b_obs : q.obstacles) {
            if (b_obs->id == q.conn.src || b_obs->id == q.conn.dst) {
              continue;
            }
            if (Crosses(a, b, obs_rect(b_obs))) {
              ok = false;
              break;
            }
          }
        }
        if (ok && check_wires) {
          for (const OccupiedSegment& occ : *q.occupied_wires) {
            if (occ.src_block == q.conn.src && occ.src_pin == q.conn.sp) {
              continue;
            }
            if (a.y == b.y && std::abs(occ.u.y - occ.v.y) <= 1e-6 &&
                std::abs(occ.u.y - a.y) <= wire_match_eps) {
              const double ov0 =
                  std::max(std::min(a.x, b.x), std::min(occ.u.x, occ.v.x));
              const double ov1 =
                  std::min(std::max(a.x, b.x), std::max(occ.u.x, occ.v.x));
              if (ov1 - ov0 > 1e-3) {
                ok = false;
                break;
              }
            } else if (a.x == b.x && std::abs(occ.u.x - occ.v.x) <= 1e-6 &&
                       std::abs(occ.u.x - a.x) <= wire_match_eps) {
              const double ov0 =
                  std::max(std::min(a.y, b.y), std::min(occ.u.y, occ.v.y));
              const double ov1 =
                  std::min(std::max(a.y, b.y), std::max(occ.u.y, occ.v.y));
              if (ov1 - ov0 > 1e-3) {
                ok = false;
                break;
              }
            }
          }
        }
        if (ok) {
          return {a, b};
        }
      }
    }

    thread_local SolverWorkspace ws;
    auto& xs = ws.xs;
    auto& ys = ws.ys;
    xs.clear();
    ys.clear();
    xs.reserve(q.obstacles.size() * 2 + 8);
    ys.reserve(q.obstacles.size() * 2 + 8);

    xs.push_back(a.x);
    xs.push_back(b.x);
    ys.push_back(a.y);
    ys.push_back(b.y);

    double min_x = std::min(a.x, b.x);
    double max_x = std::max(a.x, b.x);
    double min_y = std::min(a.y, b.y);
    double max_y = std::max(a.y, b.y);
    const double target_stub = q.cfg.pin_stub;
    double stub_xs[4] = {};
    int n_stub_x = 0;
    double stub_ys[4] = {};
    int n_stub_y = 0;
    if (target_stub > q.cfg.buffer + 1e-6) {
      auto push_pin_stubs = [&](Point pt, unsigned dirs) {
        if (dirs & kLeft) {
          const double vx = pt.x - target_stub;
          xs.push_back(vx);
          stub_xs[n_stub_x++] = vx;
          min_x = std::min(min_x, vx);
        }
        if (dirs & kRight) {
          const double vx = pt.x + target_stub;
          xs.push_back(vx);
          stub_xs[n_stub_x++] = vx;
          max_x = std::max(max_x, vx);
        }
        if (dirs & kUp) {
          const double vy = pt.y - target_stub;
          ys.push_back(vy);
          stub_ys[n_stub_y++] = vy;
          min_y = std::min(min_y, vy);
        }
        if (dirs & kDown) {
          const double vy = pt.y + target_stub;
          ys.push_back(vy);
          stub_ys[n_stub_y++] = vy;
          max_y = std::max(max_y, vy);
        }
      };
      push_pin_stubs(a, sp->dirs);
      push_pin_stubs(b, dp->dirs);
    }
    if (eff_min_dst_stub > 0.0) {
      if (dp->dirs & kLeft) {
        const double vx = b.x - eff_min_dst_stub;
        xs.push_back(vx);
        min_x = std::min(min_x, vx);
      }
      if (dp->dirs & kRight) {
        const double vx = b.x + eff_min_dst_stub;
        xs.push_back(vx);
        max_x = std::max(max_x, vx);
      }
      if (dp->dirs & kUp) {
        const double vy = b.y - eff_min_dst_stub;
        ys.push_back(vy);
        min_y = std::min(min_y, vy);
      }
      if (dp->dirs & kDown) {
        const double vy = b.y + eff_min_dst_stub;
        ys.push_back(vy);
        max_y = std::max(max_y, vy);
      }
    }
    for (const Block* b_obs : q.obstacles) {
      const Rect r = obs_rect(b_obs);
      xs.push_back(r.l);
      xs.push_back(r.r);
      ys.push_back(r.t);
      ys.push_back(r.b);
      min_x = std::min(min_x, r.l);
      max_x = std::max(max_x, r.r);
      min_y = std::min(min_y, r.t);
      max_y = std::max(max_y, r.b);
    }

    const double pad_out = std::max(q.cfg.buffer * 2.0, 32.0);
    xs.push_back(min_x - pad_out);
    xs.push_back(max_x + pad_out);
    ys.push_back(min_y - pad_out);
    ys.push_back(max_y + pad_out);

    DedupPreservePins(&xs, a.x, b.x);
    DedupPreservePins(&ys, a.y, b.y);
    InjectChannelMidlines(&xs, q.cfg.buffer);
    InjectChannelMidlines(&ys, q.cfg.buffer);

    const int w = static_cast<int>(xs.size());
    const int h = static_cast<int>(ys.size());
    if (w < 2 || h < 2) {
      return {};
    }
    constexpr size_t kMaxGridStates = size_t{1} << 22;
    if (static_cast<size_t>(w) > kMaxGridStates / 4 / static_cast<size_t>(h)) {
      return {};
    }
    const size_t num_states =
        static_cast<size_t>(w) * static_cast<size_t>(h) * 4;

    const int sx = FindCoordIndex(xs, a.x);
    const int sy = FindCoordIndex(ys, a.y);
    const int gx = FindCoordIndex(xs, b.x);
    const int gy = FindCoordIndex(ys, b.y);
    if (sx < 0 || sy < 0 || gx < 0 || gy < 0) {
      return {};
    }

    auto& edge_h = ws.edge_h;
    auto& edge_v = ws.edge_v;
    edge_h.assign(static_cast<size_t>(h) * static_cast<size_t>(w - 1), 0);
    edge_v.assign(static_cast<size_t>(h - 1) * static_cast<size_t>(w), 0);

    constexpr double kBorderEps = 1e-9;
    for (const Block* b_obs : q.obstacles) {
      std::uint8_t bit = 0;
      if (b_obs->id == q.conn.src) {
        bit |= kBlkSrc;
      }
      if (b_obs->id == q.conn.dst) {
        bit |= kBlkDst;
      }
      if (b_obs->id != q.conn.src && b_obs->id != q.conn.dst) {
        bit |= kBlkOther;
      }

      const Rect r = obs_rect(b_obs);

      const int hx0 = std::max(
          0, static_cast<int>(std::lower_bound(xs.begin(), xs.end(), r.l) -
                              xs.begin()) -
                 1);
      const int hx1 = std::min(
          w - 1, static_cast<int>(std::upper_bound(xs.begin(), xs.end(), r.r) -
                                  xs.begin()));
      const int hy0 = static_cast<int>(
          std::upper_bound(ys.begin(), ys.end(), r.t) - ys.begin());
      const int hy1 = static_cast<int>(
          std::lower_bound(ys.begin(), ys.end(), r.b) - ys.begin());
      for (int iy = hy0; iy < hy1; ++iy) {
        if (!(r.t < ys[iy] && ys[iy] < r.b)) {
          continue;
        }
        std::uint8_t* row_ptr = edge_h.data() + static_cast<size_t>(iy) *
                                                    static_cast<size_t>(w - 1);
        for (int ix = hx0; ix < hx1; ++ix) {
          if (xs[ix + 1] > r.l && xs[ix] < r.r) {
            row_ptr[ix] |= bit;
          }
        }
      }

      for (double border_y : {r.t, r.b}) {
        const int bt0 = std::max(
            0, static_cast<int>(std::lower_bound(ys.begin(), ys.end(),
                                                 border_y - kBorderEps) -
                                ys.begin()));
        const int bt1 = std::min(
            h, static_cast<int>(std::upper_bound(ys.begin(), ys.end(),
                                                 border_y + kBorderEps) -
                                ys.begin()));
        for (int iy = bt0; iy < bt1; ++iy) {
          std::uint8_t* row_ptr =
              edge_h.data() +
              static_cast<size_t>(iy) * static_cast<size_t>(w - 1);
          for (int ix = hx0; ix < hx1; ++ix) {
            if (xs[ix + 1] > r.l && xs[ix] < r.r) {
              row_ptr[ix] |= kEdgeBorder;
            }
          }
        }
      }

      const int vy0 = std::max(
          0, static_cast<int>(std::lower_bound(ys.begin(), ys.end(), r.t) -
                              ys.begin()) -
                 1);
      const int vy1 = std::min(
          h - 1, static_cast<int>(std::upper_bound(ys.begin(), ys.end(), r.b) -
                                  ys.begin()));
      const int vx0 = static_cast<int>(
          std::upper_bound(xs.begin(), xs.end(), r.l) - xs.begin());
      const int vx1 = static_cast<int>(
          std::lower_bound(xs.begin(), xs.end(), r.r) - xs.begin());
      for (int iy = vy0; iy < vy1; ++iy) {
        if (!(ys[iy + 1] > r.t && ys[iy] < r.b)) {
          continue;
        }
        std::uint8_t* row_ptr =
            edge_v.data() + static_cast<size_t>(iy) * static_cast<size_t>(w);
        for (int ix = vx0; ix < vx1; ++ix) {
          if (r.l < xs[ix] && xs[ix] < r.r) {
            row_ptr[ix] |= bit;
          }
        }
      }

      for (double border_x : {r.l, r.r}) {
        const int bx0 = std::max(
            0, static_cast<int>(std::lower_bound(xs.begin(), xs.end(),
                                                 border_x - kBorderEps) -
                                xs.begin()));
        const int bx1 = std::min(
            w, static_cast<int>(std::upper_bound(xs.begin(), xs.end(),
                                                 border_x + kBorderEps) -
                                xs.begin()));
        for (int iy = vy0; iy < vy1; ++iy) {
          if (!(ys[iy + 1] > r.t && ys[iy] < r.b)) {
            continue;
          }
          std::uint8_t* row_ptr =
              edge_v.data() + static_cast<size_t>(iy) * static_cast<size_t>(w);
          for (int ix = bx0; ix < bx1; ++ix) {
            row_ptr[ix] |= kEdgeBorder;
          }
        }
      }
    }

    if (n_stub_x > 0) {
      for (int i = 0; i < n_stub_x; ++i) {
        const int ix = FindCoordIndex(xs, stub_xs[i]);
        if (ix >= 0 && ix < w && std::abs(xs[ix] - stub_xs[i]) <= 1e-6) {
          for (int iy = 0; iy < h - 1; ++iy) {
            edge_v[static_cast<size_t>(iy) * static_cast<size_t>(w) +
                   static_cast<size_t>(ix)] |= kEdgePinStub;
          }
        }
      }
    }
    if (n_stub_y > 0) {
      for (int i = 0; i < n_stub_y; ++i) {
        const int iy = FindCoordIndex(ys, stub_ys[i]);
        if (iy >= 0 && iy < h && std::abs(ys[iy] - stub_ys[i]) <= 1e-6) {
          std::uint8_t* row_ptr =
              edge_h.data() +
              static_cast<size_t>(iy) * static_cast<size_t>(w - 1);
          for (int ix = 0; ix < w - 1; ++ix) {
            row_ptr[ix] |= kEdgePinStub;
          }
        }
      }
    }

    if (check_wires) {
      auto mark_wire_edges = [&](bool horiz, double fixed, double lo,
                                 double hi) {
        const auto& fixed_coords = horiz ? ys : xs;
        const auto& span_coords = horiz ? xs : ys;
        const int f_limit = horiz ? h : w;
        const int s_limit = horiz ? (w - 1) : (h - 1);
        const int f0 = std::max(
            0, static_cast<int>(std::lower_bound(fixed_coords.begin(),
                                                 fixed_coords.end(),
                                                 fixed - wire_match_eps) -
                                fixed_coords.begin()));
        const int f1 = std::min(
            f_limit, static_cast<int>(std::upper_bound(fixed_coords.begin(),
                                                       fixed_coords.end(),
                                                       fixed + wire_match_eps) -
                                      fixed_coords.begin()));
        if (f0 >= f1) return;
        const int s0 = std::max(
            0, static_cast<int>(std::lower_bound(span_coords.begin(),
                                                 span_coords.end(), lo) -
                                span_coords.begin()) -
                   1);
        const int s1 = std::min(
            s_limit, static_cast<int>(std::upper_bound(span_coords.begin(),
                                                       span_coords.end(), hi) -
                                      span_coords.begin()));
        if (horiz) {
          for (int iy = f0; iy < f1; ++iy) {
            std::uint8_t* row_ptr =
                edge_h.data() +
                static_cast<size_t>(iy) * static_cast<size_t>(w - 1);
            for (int ix = s0; ix < s1; ++ix) {
              if (xs[ix + 1] > lo + 1e-3 && xs[ix] < hi - 1e-3) {
                row_ptr[ix] |= kEdgeWireOccupied;
              }
            }
          }
        } else {
          for (int iy = s0; iy < s1; ++iy) {
            if (!(ys[iy + 1] > lo + 1e-3 && ys[iy] < hi - 1e-3)) continue;
            std::uint8_t* row_ptr = edge_v.data() + static_cast<size_t>(iy) *
                                                        static_cast<size_t>(w);
            for (int ix = f0; ix < f1; ++ix) {
              row_ptr[ix] |= kEdgeWireOccupied;
            }
          }
        }
      };
      for (const OccupiedSegment& occ : *q.occupied_wires) {
        if (occ.src_block == q.conn.src && occ.src_pin == q.conn.sp) {
          continue;
        }
        if (std::abs(occ.u.y - occ.v.y) <= 1e-6 &&
            std::abs(occ.u.x - occ.v.x) > 1e-6) {
          mark_wire_edges(true, 0.5 * (occ.u.y + occ.v.y),
                          std::min(occ.u.x, occ.v.x),
                          std::max(occ.u.x, occ.v.x));
        } else if (std::abs(occ.u.x - occ.v.x) <= 1e-6 &&
                   std::abs(occ.u.y - occ.v.y) > 1e-6) {
          mark_wire_edges(false, 0.5 * (occ.u.x + occ.v.x),
                          std::min(occ.u.y, occ.v.y),
                          std::max(occ.u.y, occ.v.y));
        }
      }
    }

    auto edge_flags = [&](int x0, int y0, int d_idx) -> std::uint8_t {
      if (d_idx == 0) {
        return edge_v[static_cast<size_t>(y0 - 1) * static_cast<size_t>(w) +
                      static_cast<size_t>(x0)];
      }
      if (d_idx == 1) {
        return edge_v[static_cast<size_t>(y0) * static_cast<size_t>(w) +
                      static_cast<size_t>(x0)];
      }
      if (d_idx == 2) {
        return edge_h[static_cast<size_t>(y0) * static_cast<size_t>(w - 1) +
                      static_cast<size_t>(x0 - 1)];
      }
      return edge_h[static_cast<size_t>(y0) * static_cast<size_t>(w - 1) +
                    static_cast<size_t>(x0)];
    };

    auto step_length = [&](int x0, int y0, int x1, int y1) -> double {
      return std::abs(xs[x1] - xs[x0]) + std::abs(ys[y1] - ys[y0]);
    };

    const bool same_block = (q.conn.src == q.conn.dst);
    const std::uint8_t dst_escape_blk =
        same_block ? kBlkOther : static_cast<std::uint8_t>(kBlkOther | kBlkSrc);
    const std::uint8_t src_escape_blk =
        same_block ? kBlkOther : static_cast<std::uint8_t>(kBlkOther | kBlkDst);

    auto short_stub_penalty = [&](double dist) -> double {
      if (target_stub <= q.cfg.buffer + 1e-6) {
        return 0.0;
      }
      const double shortfall = target_stub - dist;
      return (shortfall > 1e-6) ? (2.5 * shortfall + 8.0) : 0.0;
    };

    const double dst_target = std::max(target_stub, eff_min_dst_stub);
    auto dst_short_stub_penalty = [&](double dist) -> double {
      if (dst_target <= q.cfg.buffer + 1e-6) {
        return 0.0;
      }
      const double shortfall = dst_target - dist;
      return (shortfall > 1e-6) ? (2.5 * shortfall + 8.0) : 0.0;
    };

    // Four rays, at most two entries each. Append by direction and nearest
    // turn first. Unique-approach detection below compares the two ends and
    // reserves the run to entries[0]; cost-sorting would invalidate both.
    EntryTarget entries[8];
    int num_entries = 0;
    for (int d_out_idx = 0; d_out_idx < 4; ++d_out_idx) {
      if ((kDirMask[d_out_idx] & dp->dirs) == 0) {
        continue;
      }
      int cx = gx;
      int cy = gy;
      double base_cost = 0.0;
      double wire_penalty = 0.0;
      int steps = 0;
      bool found_first = false;
      int first_cx = -1;
      int first_cy = -1;
      int last_cx = -1;
      int last_cy = -1;
      double last_base_cost = 0.0;
      double last_wire_penalty = 0.0;
      double last_dist = 0.0;
      for (;;) {
        const int nx = cx + kDirDx[d_out_idx];
        const int ny = cy + kDirDy[d_out_idx];
        if (nx < 0 || nx >= w || ny < 0 || ny >= h) {
          break;
        }
        if (steps == 0 && !dst->rect.Inside(b) &&
            Crosses({xs[cx], ys[cy]}, {xs[nx], ys[ny]}, dst->rect)) {
          break;
        }
        const std::uint8_t f = edge_flags(cx, cy, d_out_idx);
        if (q.occupied_hard && (f & kEdgeWireOccupied)) {
          break;
        }
        if (found_first) {
          if (f & kBlkAny) {
            break;
          }
          const double next_dist =
              std::abs(xs[nx] - b.x) + std::abs(ys[ny] - b.y);
          if (next_dist > dst_target + 1e-6) {
            break;
          }
        } else if (f & dst_escape_blk) {
          break;
        }
        base_cost += step_length(cx, cy, nx, ny);
        if (f & kEdgeWireOccupied) {
          wire_penalty += q.cfg.wire_overlap_penalty;
        }
        cx = nx;
        cy = ny;
        ++steps;
        if (!bb.Inside({xs[cx], ys[cy]})) {
          const double dist = std::abs(xs[cx] - b.x) + std::abs(ys[cy] - b.y);
          if (dist < eff_min_dst_stub - 1e-6) {
            continue;
          }
          if (!found_first) {
            entries[num_entries++] = {cx,
                                      cy,
                                      kOppIdx[d_out_idx],
                                      d_out_idx,
                                      base_cost + dst_short_stub_penalty(dist),
                                      wire_penalty};
            if (dst_target <= q.cfg.buffer + 1e-6 ||
                dist >= dst_target - 1e-6) {
              break;
            }
            found_first = true;
            first_cx = cx;
            first_cy = cy;
            last_cx = cx;
            last_cy = cy;
            last_base_cost = base_cost;
            last_wire_penalty = wire_penalty;
            last_dist = dist;
          } else {
            last_cx = cx;
            last_cy = cy;
            last_base_cost = base_cost;
            last_wire_penalty = wire_penalty;
            last_dist = dist;
            if (dist >= dst_target - 1e-6) {
              break;
            }
          }
        }
      }
      if (found_first && (last_cx != first_cx || last_cy != first_cy)) {
        entries[num_entries++] = {
            last_cx,
            last_cy,
            kOppIdx[d_out_idx],
            d_out_idx,
            last_base_cost + dst_short_stub_penalty(last_dist),
            last_wire_penalty};
      }
    }
    if (num_entries == 0) {
      return {};
    }

    auto& heap = ws.heap;
    HeapCmp cmp;

    const double abx = b.x - a.x;
    const double aby = b.y - a.y;
    const double ab_len = std::hypot(abx, aby);
    const double line_nx = ab_len > 1.0 ? -aby / ab_len : 0.0;
    const double line_ny = ab_len > 1.0 ? abx / ab_len : 0.0;
    const bool truncated_window = q.obstacles.size() >= q.cfg.budget;
    auto perp_dist = [&](double x, double y) -> double {
      return ab_len > 1.0 ? std::abs((x - a.x) * line_nx + (y - a.y) * line_ny)
                          : 0.0;
    };

    // A cell may be visited from different directions, and the entry ray
    // jumps over intermediate cells. Check the whole path before accepting
    // a goal, so a cheaper loop cannot stop the search for a legal entry.
    std::vector<Point> best_reverse;
    auto accept_goal = [&](std::int32_t state) {
      auto& rev = ws.raw_pts;
      rev.clear();
      rev.push_back(b);
      for (std::int32_t s = state; s != -1; s = ws.parent[s]) {
        const int cell = s >> 2;
        const int iy = cell / w;
        const int ix = cell - iy * w;
        rev.push_back({xs[ix], ys[iy]});
      }
      rev.push_back(a);
      SimplifyOrthoPoints(&rev);
      if (HasOrthoSelfContact(rev, 1, rev.size() - 1)) {
        return false;
      }
      best_reverse.assign(rev.begin(), rev.end());
      return true;
    };

    auto run_a_star = [&](double heuristic_weight, double corridor_weight,
                          unsigned max_pops, bool* budget_exhausted,
                          double wire_penalty_scale = 1.0) -> bool {
      *budget_exhausted = false;
      const double wire_pen = q.cfg.wire_overlap_penalty * wire_penalty_scale;
      ws.PrepareStates(num_states);
      const std::uint32_t stamp = ws.run_stamp;

      // A unique approach has a mandatory straight run from its nearest
      // possible turn to the pin. A cheaper path through this run would
      // otherwise close states also needed by a longer, legal approach.
      if (eff_min_dst_stub > dst_buf &&
          entries[0].d_out_idx == entries[num_entries - 1].d_out_idx) {
        const auto& entry = entries[0];
        const int d = entry.d_out_idx;
        int cx = gx;
        int cy = gy;
        while (cx != entry.ix || cy != entry.iy) {
          std::fill_n(ws.closed_stamp.begin() + ((cy * w + cx) << 2), 4, stamp);
          cx += kDirDx[d];
          cy += kDirDy[d];
        }
      }

      auto push_start = [&](std::int32_t s, double g, double f) {
        if (ws.visited_stamp[s] != stamp || g < ws.g_cost[s]) {
          ws.visited_stamp[s] = stamp;
          ws.g_cost[s] = g;
          ws.parent[s] = -1;
          heap.push_back({f, g, s});
          std::push_heap(heap.begin(), heap.end(), cmp);
        }
      };

      auto push_escaped_start = [&](int ex, int ey, int d0, double escape_cost,
                                    double dist) {
        const double total_cost = escape_cost + short_stub_penalty(dist);
        const std::int32_t s0 = ((ey * w + ex) << 2) | d0;
        const double heuristic =
            std::abs(xs[ex] - b.x) + std::abs(ys[ey] - b.y) +
            MinRemainingBends(xs[ex], ys[ey], b, d0, dp->dirs) * q.cfg.penalty;
        const double c_bias = corridor_weight > 0.0
                                  ? corridor_weight * perp_dist(xs[ex], ys[ey])
                                  : 0.0;
        push_start(s0, total_cost,
                   total_cost + heuristic_weight * heuristic + c_bias);
      };

      for (int d0 = 0; d0 < 4; ++d0) {
        if ((kDirMask[d0] & sp->dirs) == 0) {
          continue;
        }
        int cx = sx;
        int cy = sy;
        double cost = 0.0;
        int steps = 0;
        bool found_first = false;
        int first_cx = -1;
        int first_cy = -1;
        int last_cx = -1;
        int last_cy = -1;
        double last_cost = 0.0;
        double last_dist = 0.0;
        for (;;) {
          const int nx = cx + kDirDx[d0];
          const int ny = cy + kDirDy[d0];
          if (nx < 0 || nx >= w || ny < 0 || ny >= h) {
            break;
          }
          if (steps == 0 && !src->rect.Inside(a) &&
              Crosses({xs[cx], ys[cy]}, {xs[nx], ys[ny]}, src->rect)) {
            break;
          }
          const std::uint8_t f = edge_flags(cx, cy, d0);
          if (q.occupied_hard && (f & kEdgeWireOccupied)) {
            break;
          }
          if (found_first) {
            if (f & kBlkAny) {
              break;
            }
            const double next_dist =
                std::abs(xs[nx] - a.x) + std::abs(ys[ny] - a.y);
            if (next_dist > target_stub + 1e-6) {
              break;
            }
          } else if (f & src_escape_blk) {
            break;
          }
          cost += step_length(cx, cy, nx, ny) +
                  ((f & kEdgeWireOccupied) ? wire_pen : 0.0);
          cx = nx;
          cy = ny;
          ++steps;
          if (!aa.Inside({xs[cx], ys[cy]})) {
            const double dist = std::abs(xs[cx] - a.x) + std::abs(ys[cy] - a.y);
            if (!found_first) {
              push_escaped_start(cx, cy, d0, cost, dist);
              if (target_stub <= q.cfg.buffer + 1e-6 ||
                  dist >= target_stub - 1e-6) {
                break;
              }
              found_first = true;
              first_cx = cx;
              first_cy = cy;
              last_cx = cx;
              last_cy = cy;
              last_cost = cost;
              last_dist = dist;
            } else {
              last_cx = cx;
              last_cy = cy;
              last_cost = cost;
              last_dist = dist;
              if (dist >= target_stub - 1e-6) {
                break;
              }
            }
          }
        }
        if (found_first && (last_cx != first_cx || last_cy != first_cy)) {
          push_escaped_start(last_cx, last_cy, d0, last_cost, last_dist);
        }
      }

      if (heap.empty()) {
        return false;
      }

      double best_goal_cost = std::numeric_limits<double>::infinity();
      unsigned pops = 0;

      while (!heap.empty()) {
        const HeapNode cur = heap.front();
        std::pop_heap(heap.begin(), heap.end(), cmp);
        heap.pop_back();

        if (cur.state == -2) {
          if (cur.g <= best_goal_cost) {
            return true;
          }
          continue;
        }

        if (ws.closed_stamp[cur.state] == stamp ||
            cur.g > ws.g_cost[cur.state]) {
          continue;
        }
        if (pops >= max_pops) {
          *budget_exhausted = true;
          return false;
        }
        ++pops;
        ws.closed_stamp[cur.state] = stamp;

        const int cell = cur.state >> 2;
        const int cur_dir = cur.state & 3;
        const int iy = cell / w;
        const int ix = cell - iy * w;

        for (int ei = 0; ei < num_entries; ++ei) {
          const auto& e = entries[ei];
          if (e.ix != ix || e.iy != iy || cur_dir == e.d_out_idx) {
            continue;
          }
          const double cand_g =
              cur.g + e.base_cost + wire_penalty_scale * e.wire_penalty +
              (cur_dir != e.d_enter_idx ? q.cfg.penalty : 0.0);
          if (cand_g < best_goal_cost && accept_goal(cur.state)) {
            best_goal_cost = cand_g;
            heap.push_back({cand_g, cand_g, -2});
            std::push_heap(heap.begin(), heap.end(), cmp);
          }
        }

        for (int d = 0; d < 4; ++d) {
          if (d == kOppIdx[cur_dir]) {
            continue;
          }
          const int nx = ix + kDirDx[d];
          const int ny = iy + kDirDy[d];
          if (nx < 0 || nx >= w || ny < 0 || ny >= h) {
            continue;
          }
          const std::uint8_t f = edge_flags(ix, iy, d);
          if ((f & kBlkAny) || (q.occupied_hard && (f & kEdgeWireOccupied))) {
            continue;
          }

          const std::int32_t ns = ((ny * w + nx) << 2) | d;
          if (ws.closed_stamp[ns] == stamp) {
            continue;
          }

          const double ng = cur.g + step_length(ix, iy, nx, ny) +
                            (d != cur_dir ? q.cfg.penalty : 0.0) +
                            ((f & kEdgeBorder) ? 1e-4 : 0.0) +
                            ((f & kEdgePinStub) ? 1e-5 : 0.0) +
                            ((f & kEdgeWireOccupied) ? wire_pen : 0.0);
          if (ws.visited_stamp[ns] != stamp || ng < ws.g_cost[ns]) {
            ws.visited_stamp[ns] = stamp;
            ws.g_cost[ns] = ng;
            ws.parent[ns] = cur.state;
            const double heuristic =
                std::abs(xs[nx] - b.x) + std::abs(ys[ny] - b.y) +
                MinRemainingBends(xs[nx], ys[ny], b, d, dp->dirs) *
                    q.cfg.penalty;
            const double c_bias =
                corridor_weight > 0.0
                    ? corridor_weight * perp_dist(xs[nx], ys[ny])
                    : 0.0;
            heap.push_back(
                {ng + heuristic_weight * heuristic + c_bias, ng, ns});
            std::push_heap(heap.begin(), heap.end(), cmp);
          }
        }
      }
      return false;
    };

    timer.Begin(&Profile::search_ms);

    // Three-pass search schedule:
    // 1) Admissible A* (weight 1.0) with a tight expansion cap for optimal
    // bends.
    // 2) Weighted A* (1.15-1.35) with optional corridor bias if Pass 1 hits
    // cap.
    // 3) Strongly greedy fallback (weight 2.5, soft wire-overlap penalty 0.0).
    // When q.occupied_hard is true, Pass 1 uses an 800-node cap and Passes 2/3
    // are skipped to fail fast rather than burning budget on blocked corridors.
    bool pass1_budget_exhausted = false;
    // Pass 1: exact admissible A* with tight cap (preserves channel centering).
    const unsigned pass1_cap =
        q.occupied_hard ? 800u : (truncated_window ? 800u : 2500u);
    bool goal_found = run_a_star(1.0, 0.0, pass1_cap, &pass1_budget_exhausted);
    // Pass 2: gentle corridor-guided weighted A* fallback on same grid.
    bool pass2_budget_exhausted = false;
    if (!goal_found && pass1_budget_exhausted && !q.occupied_hard) {
      const double pass2_weight = truncated_window ? 1.35 : 1.15;
      const double pass2_corridor = truncated_window ? 0.02 : 0.0;
      const unsigned pass2_cap = truncated_window ? 7000u : 20000u;
      goal_found = run_a_star(pass2_weight, pass2_corridor, pass2_cap,
                              &pass2_budget_exhausted, 1.0);
    }
    // Pass 3: fast strongly-greedy fallback relaxing soft wire-overlap penalty.
    if (!goal_found && pass2_budget_exhausted && !q.occupied_hard) {
      bool pass3_budget_exhausted = false;
      goal_found = run_a_star(2.5, 0.05, 8000u, &pass3_budget_exhausted, 0.0);
    }

    timer.Begin(&Profile::native_other_ms);
    std::vector<Point> out;
    if (goal_found) {
      out = std::move(best_reverse);
      std::reverse(out.begin(), out.end());
    }

    return out;
  }
};

}  // namespace

std::shared_ptr<const LocalRouteSolver> LazyHananAStarSolver() {
  return std::make_shared<LazyHananAStarSolverImpl>();
}

}  // namespace localroute
