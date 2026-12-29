// Core L0 geometry primitives, connector/block/route data types, routing
// configuration, and the abstract LocalRouteSolver interface.
// See docs/guide/05_routing_astar_solver.md

#ifndef LOCALROUTE_INCLUDE_LOCALROUTE_LOCAL_ROUTE_SOLVER_H_
#define LOCALROUTE_INCLUDE_LOCALROUTE_LOCAL_ROUTE_SOLVER_H_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

namespace localroute {

using Id = std::uint32_t;

struct Point {
  double x = 0.0;
  double y = 0.0;
};

inline bool operator==(Point a, Point b) { return a.x == b.x && a.y == b.y; }

struct Rect {
  double l = 0.0;
  double t = 0.0;
  double r = 0.0;
  double b = 0.0;

  Rect Pad(double d) const { return {l - d, t - d, r + d, b + d}; }

  bool Intersects(Rect a) const {
    return l <= a.r && a.l <= r && t <= a.b && a.t <= b;
  }

  // 严格开区间内部判定：边界上的点不算内部，用于区分埋入引脚与贴边引脚。
  bool Inside(Point p) const {
    return l < p.x && p.x < r && t < p.y && p.y < b;
  }
};

inline Rect Box(Point a, Point b) {
  return {std::min(a.x, b.x), std::min(a.y, b.y), std::max(a.x, b.x),
          std::max(a.y, b.y)};
}

enum Direction : unsigned {
  kUp = 1,
  kDown = 2,
  kLeft = 4,
  kRight = 8,
};

// Normalized coordinates in [0, 1]; shared electrical terminal.
// Note: Pin IDs 0 and 2147483647u (0x7fffffffu) are reserved sentinel values
// rejected by LocalOrthogonalRouter during connector validation.
struct Pin {
  Id id = 0;
  double x = 0.0;
  double y = 0.0;
  unsigned dirs = 0;
};

struct Block {
  Id id = 0;
  Rect rect;
  std::vector<Pin> pins;
};

struct Conn {
  Id id = 0;
  Id src = 0;
  Id sp = 0;
  Id dst = 0;
  Id dp = 0;
};

// 路由器核心参数分三组：
// 1) 空间网格与局部窗口：cell、padding、retries、budget；
// 2) 引线直段与净空：buffer、pin_stub、min_dst_stub、tight_clearance、
//    min_track_gap（核心库 pin_stub/min_dst_stub 默认 0，保障万级拖拽零开销）；
// 3) 拐点与通道分轨：penalty、nudge_distance、max_nudge_distance、
//    wire_overlap_penalty。
struct Config {
  static constexpr double kMaxStubLength = 10000.0;
  static bool IsValidStubLength(double value) {
    return value >= 0.0 && value <= kMaxStubLength;
  }

  double cell = 256.0;
  double padding = 250.0;
  double buffer = 8.0;
  double pin_stub = 0.0;
  double min_dst_stub = 0.0;
  double tight_clearance = 3.0;
  double min_track_gap = 4.0;
  double penalty = 50.0;
  double nudge_distance = 12.0;
  double max_nudge_distance = 36.0;
  unsigned retries = 3;
  unsigned budget = 120;
  bool settle_nudge = false;
  bool fast_paths = true;
  bool profile = false;
  bool enable_channel_nudging = true;
  double wire_overlap_penalty = 25.0;
};

// 不变量：kDisplayOnly 仅表示受困/超预算的降级展示折线，绝不得伪装为 kValid；
// kFailed 表示重合引脚或非法输入等无法出线的失败态。
enum class Status { kValid, kDisplayOnly, kFailed, kPending };

enum class Outcome {
  kNone,
  kCoincidentPins,
  kBuriedPin,
  kInvalidCandidate,
  kCollision,
  kObstacleBudget,
};

enum class RouteMethod { kNone, kReuse, kSimple, kNative, kLayered, kElectrical };

struct Profile {
  double query_ms = 0.0;
  double setup_ms = 0.0;
  double graph_ms = 0.0;
  double search_ms = 0.0;
  double validation_ms = 0.0;
  double native_other_ms = 0.0;
  unsigned invalid_attempts = 0;
  unsigned collision_attempts = 0;
  unsigned capped_attempts = 0;
};

struct Route {
  Status status = Status::kFailed;
  std::vector<Point> points;
  unsigned calls = 0;
  unsigned retries = 0;
  unsigned window = 0;
  Outcome outcome = Outcome::kNone;
  // Pending routes may retain previously validated points and method for reuse.
  RouteMethod method = RouteMethod::kNone;
  bool user_modified = false;
  Profile profile;
};

struct OccupiedSegment {
  Point u;
  Point v;
  Id src_block = 0;
  Id src_pin = 0;
};

// occupied_wires 在高频拖拽帧保持 nullptr 以避免额外开销；仅在显式整理或
// 不可分簇硬避让绕行（occupied_hard = true）时传入邻近他线。
struct Request {
  const Config& cfg;
  const Conn& conn;
  const std::vector<const Block*>& obstacles;
  bool nudge = false;
  Profile* profile = nullptr;
  const std::vector<OccupiedSegment>* occupied_wires = nullptr;
  bool occupied_hard = false;
};

// Custom solver extension point. A single LocalRouteSolver instance may be
// invoked concurrently from multiple worker threads (e.g. RouteAllParallel),
// so Solve() must be thread-safe across concurrent calls via read-only config,
// thread_local workspaces, or internal synchronization.
class LocalRouteSolver {
 public:
  virtual ~LocalRouteSolver() = default;
  virtual const char* name() const = 0;
  virtual std::vector<Point> Solve(const Request& request) const = 0;
};

std::shared_ptr<const LocalRouteSolver> LazyHananAStarSolver();

}  // namespace localroute

#endif  // LOCALROUTE_INCLUDE_LOCALROUTE_LOCAL_ROUTE_SOLVER_H_
