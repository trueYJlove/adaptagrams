// Auto-arrange and auto-route actions on CanvasWidget.
// Dispatches layered/electrical/busbar layout and records undoable pose deltas.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QApplication>
#include <QBuffer>
#include <QClipboard>
#include <QDateTime>
#include <QDebug>
#include <QFontMetricsF>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QScreen>
#include <QtGlobal>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <exception>
#include <initializer_list>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "canvas/core/interaction_config.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"
#include "localroute/electrical_layout.h"
#include "localroute/layered_layout.h"

using namespace canvas::core;

using namespace canvas_geometry;

namespace {

// Compare the actual post-fallback edit, not just the placement proposal.
// Solver counters and profile timings are not document state. Even a route
// with identical vertices is an edit if it unlocks a manual connection.
bool LayoutChangesDocument(const EditPayload& cmd) {
  const auto* arr = cmd.auto_arrange();
  if (arr &&
      (!arr->layout_poses.empty() || !arr->layout_cleared_diagonals.empty())) {
    return true;
  }
  const auto same_rect = [](localroute::Rect a, localroute::Rect b) {
    return a.l == b.l && a.t == b.t && a.r == b.r && a.b == b.b;
  };
  if (arr) {
    for (const auto& kv : arr->layout_annotation_rects) {
      if (!same_rect(kv.second.first, kv.second.second)) return true;
    }
  }
  const auto same_records = [](const auto& before, const auto& after,
                               const auto& same) {
    return std::equal(before.begin(), before.end(), after.begin(), after.end(),
                      [&](const auto& a, const auto& b) {
                        return a.first == b.first && same(a.second, b.second);
                      });
  };
  const auto same_pins = [](const auto& a, const auto& b) {
    return std::equal(a.begin(), a.end(), b.begin(), b.end(),
                      [](const localroute::Pin& p, const localroute::Pin& q) {
                        return p.id == q.id && p.dirs == q.dirs && p.x == q.x &&
                               p.y == q.y;
                      });
  };
  const auto same_route = [](const localroute::Route& a,
                             const localroute::Route& b) {
    return a.user_modified == b.user_modified && a.status == b.status &&
           a.method == b.method && a.outcome == b.outcome &&
           a.points == b.points;
  };
  return !same_records(cmd.before_rects, cmd.after_rects, same_rect) ||
         (arr && !same_records(arr->before_block_pins, arr->after_block_pins,
                               same_pins)) ||
         !same_records(cmd.before_routes, cmd.after_routes, same_route);
}

localroute::LayoutPhysicalDomain ToLayoutPhysicalDomain(
    canvas::core::PhysicalDomain domain) {
  switch (domain) {
    case canvas::core::PhysicalDomain::kNone:
      return localroute::LayoutPhysicalDomain::kNone;
    case canvas::core::PhysicalDomain::kElectrical:
      return localroute::LayoutPhysicalDomain::kElectrical;
    case canvas::core::PhysicalDomain::kMechanical:
      return localroute::LayoutPhysicalDomain::kMechanical;
    case canvas::core::PhysicalDomain::kThermal:
      return localroute::LayoutPhysicalDomain::kThermal;
    case canvas::core::PhysicalDomain::kTwoPhase:
      return localroute::LayoutPhysicalDomain::kTwoPhase;
  }
  return localroute::LayoutPhysicalDomain::kNone;
}

std::vector<std::string> TokenizeAsciiLower(const std::string& raw) {
  std::vector<std::string> tokens;
  std::string cur;
  for (unsigned char ch : raw) {
    if (std::isalnum(ch)) {
      cur.push_back(static_cast<char>(std::tolower(ch)));
    } else if (!cur.empty()) {
      tokens.push_back(std::move(cur));
      cur.clear();
    }
  }
  if (!cur.empty()) {
    tokens.push_back(std::move(cur));
  }
  return tokens;
}

localroute::ElectricalRole InferRoleFromTokens(
    const std::vector<std::string>& tokens) {
  auto is_tok = [](const std::string& tok,
                   std::initializer_list<const char*> cands) {
    for (const char* c : cands) {
      if (tok == c) {
        return true;
      }
    }
    return false;
  };
  for (std::size_t i = 0; i < tokens.size(); ++i) {
    const std::string& tok = tokens[i];
    if (is_tok(tok, {"ground", "gnd", "earth", "agnd", "dgnd", "pgnd",
                     "groundref"}) ||
        (i + 1 < tokens.size() &&
         ((tok == "ground" &&
           (tokens[i + 1] == "ref" || tokens[i + 1] == "reference")) ||
          (tok == "electrical" && tokens[i + 1] == "reference")))) {
      return localroute::ElectricalRole::kGroundRef;
    }
  }
  for (std::size_t i = 0; i < tokens.size(); ++i) {
    const std::string& tok = tokens[i];
    if (is_tok(tok, {"vcc", "vdd", "vss", "busbar", "powerrail", "supplyrail",
                     "dcbus"}) ||
        (i + 1 < tokens.size() &&
         ((tok == "power" && tokens[i + 1] == "rail") ||
          (tok == "supply" && tokens[i + 1] == "rail") ||
          (tok == "dc" && tokens[i + 1] == "bus")))) {
      return localroute::ElectricalRole::kPowerRail;
    }
  }
  for (const std::string& tok : tokens) {
    if (is_tok(tok, {"transformer", "optocoupler", "optoisolator", "isolator",
                     "isolation", "galvanic"})) {
      return localroute::ElectricalRole::kIsolationBarrier;
    }
  }
  for (std::size_t i = 0; i < tokens.size(); ++i) {
    const std::string& tok = tokens[i];
    if (tok == "3phase" ||
        (i + 1 < tokens.size() && (tok == "three" || tok == "3") &&
         tokens[i + 1] == "phase")) {
      return localroute::ElectricalRole::kThreePhaseBundle;
    }
  }
  for (std::size_t i = 0; i < tokens.size(); ++i) {
    const std::string& tok = tokens[i];
    if (is_tok(tok, {"battery", "vsource", "isource", "powersource",
                     "powersupply", "dcsource", "acsource", "voltagesource",
                     "currentsource", "supply"})) {
      return localroute::ElectricalRole::kSource;
    }
    if (tok == "source") {
      const bool has_passive_prefix =
          (i > 0 && is_tok(tokens[i - 1], {"r", "res", "resistor", "z",
                                           "impedance", "l", "c"}));
      if (!has_passive_prefix) {
        return localroute::ElectricalRole::kSource;
      }
    }
  }
  for (const std::string& tok : tokens) {
    if (is_tok(tok, {"sensor", "voltmeter", "ammeter", "probe"})) {
      return localroute::ElectricalRole::kSensor;
    }
  }
  for (const std::string& tok : tokens) {
    if (is_tok(tok, {"load", "rload"})) {
      return localroute::ElectricalRole::kLoad;
    }
  }
  return localroute::ElectricalRole::kAuto;
}

localroute::ElectricalRole InferElectricalRole(const CanvasBlockState& vis) {
  if (vis.kind == BlockKind::kBusbar || vis.shape == BlockShape::kBusbar ||
      vis.type_id == "builtin.power.busbar") {
    return localroute::ElectricalRole::kBusbar;
  }
  if (vis.kind != BlockKind::kPhysicalComponent ||
      vis.domain != canvas::core::PhysicalDomain::kElectrical ||
      vis.secondary_domain != canvas::core::PhysicalDomain::kNone) {
    return localroute::ElectricalRole::kAuto;
  }
  if (vis.type_id == "builtin.power.sync_generator") {
    return localroute::ElectricalRole::kSource;
  }
  if (vis.type_id == "builtin.power.load") {
    return localroute::ElectricalRole::kLoad;
  }
  if (vis.type_id == "builtin.power.transmission_line") {
    return localroute::ElectricalRole::kTransmissionLine;
  }
  if (vis.type_id == "builtin.power.two_winding_xfmr") {
    return localroute::ElectricalRole::kIsolationBarrier;
  }
  if (vis.type_id == "builtin.power.circuit_breaker") {
    return localroute::ElectricalRole::kBreakerSwitch;
  }
  if (vis.type_id == "builtin.power.three_phase_fault") {
    return localroute::ElectricalRole::kFaultBranch;
  }
  const localroute::ElectricalRole by_type =
      InferRoleFromTokens(TokenizeAsciiLower(vis.type_id));
  if (by_type != localroute::ElectricalRole::kAuto) {
    return by_type;
  }
  return InferRoleFromTokens(TokenizeAsciiLower(vis.name));
}

int InferPhaseIndex(const std::string& raw_name) {
  if (raw_name.empty()) {
    return -1;
  }
  const std::vector<std::string> tokens = TokenizeAsciiLower(raw_name);
  if (tokens.empty()) {
    return -1;
  }

  int found = -1;
  bool ambiguous = false;
  auto record = [&](int phase) {
    if (phase < 0 || phase > 2) {
      return;
    }
    if (found != -1 && found != phase) {
      ambiguous = true;
    } else {
      found = phase;
    }
  };

  bool has_phase_ctx = false;
  for (std::size_t i = 0; i < tokens.size(); ++i) {
    const std::string& tok = tokens[i];
    if (tok == "phase" || tok == "ph" || tok == "line" || tok == "3ph" ||
        tok == "three" || tok == "ac" || tok == "bus" || tok == "grid" ||
        tok == "abc" || tok == "uvw") {
      has_phase_ctx = true;
    }
    if ((tok == "phase" || tok == "ph" || tok == "line") &&
        i + 1 < tokens.size()) {
      const std::string& nxt = tokens[i + 1];
      if (nxt == "a" || nxt == "1") {
        record(0);
        ++i;
        continue;
      }
      if (nxt == "b" || nxt == "2") {
        record(1);
        ++i;
        continue;
      }
      if (nxt == "c" || nxt == "3") {
        record(2);
        ++i;
        continue;
      }
    }
    if (tok == "phasea" || tok == "va" || tok == "ia" || tok == "ua") {
      record(0);
    } else if (tok == "phaseb" || tok == "vb" || tok == "ib" || tok == "ub") {
      record(1);
    } else if (tok == "phasec" || tok == "vc" || tok == "ic" || tok == "uc") {
      record(2);
    }
  }
  if (ambiguous) {
    return -1;
  }
  if (found != -1) {
    return found;
  }

  if (tokens.size() == 1) {
    const std::string& tok = tokens.front();
    if (tok == "a" || tok == "l1") {
      return 0;
    }
    if (tok == "b" || tok == "l2") {
      return 1;
    }
    if (tok == "c" || tok == "l3") {
      return 2;
    }
  } else if (has_phase_ctx) {
    for (const std::string& tok : tokens) {
      if (tok == "l1") {
        record(0);
      } else if (tok == "l2") {
        record(1);
      } else if (tok == "l3") {
        record(2);
      }
    }
  }
  return ambiguous ? -1 : found;
}

// 在局部避障与跟随注释平移之后、任何路由/视觉/撤销栈或缓存变更之前执行预检：
// 校验候选坐标有限且在 [-1e7, 1e7] 内、网格合法且引脚 ID 不变；失败不改状态。
bool CanPublishLayout(const localroute::LocalOrthogonalRouter& view,
                      const EditPayload& cmd,
                      const localroute::LayoutResult& result) {
  const auto* arr = cmd.auto_arrange();
  static const std::vector<
      std::pair<localroute::Id, std::vector<localroute::Pin>>>
      kNoPins;
  const auto& after_pins = arr ? arr->after_block_pins : kNoPins;
  try {
    view.CheckLayoutUpdates(cmd.after_rects, after_pins);
  } catch (const std::logic_error&) {
    return false;
  }
  // UpdateBlockPins can remove connectors. Layout may move pins, but must
  // never change their identity (including pins connected outside a selection).
  for (const auto& [id, pins] : after_pins) {
    const auto& old = view.block(id).pins;
    if (old.size() != pins.size()) return false;
    if (std::equal(old.begin(), old.end(), pins.begin(),
                   [](const auto& a, const auto& b) { return a.id == b.id; })) {
      continue;
    }
    std::unordered_set<localroute::Id> ids;
    for (const auto& pin : pins) ids.insert(pin.id);
    for (const auto& pin : old) {
      if (!ids.count(pin.id)) return false;
    }
  }
  // Project loading clamps these coordinates. Reject instead of silently
  // changing the layout after a save/reopen cycle.
  const auto in_range = [](double value) { return std::abs(value) <= 1e7; };
  if (arr) {
    for (const auto& entry : arr->layout_annotation_rects) {
      const auto& r = entry.second.second;
      if (!(r.l <= r.r && r.t <= r.b && in_range(r.l) && in_range(r.r) &&
            in_range(r.t) && in_range(r.b))) {
        return false;
      }
    }
  }
  for (const auto& route : result.layered_routes) {
    for (const auto& pt : route.second) {
      if (!in_range(pt.x) || !in_range(pt.y)) return false;
    }
  }
  return true;
}

template <typename Commit>
bool RetryBoundaryPlacement(const localroute::LocalOrthogonalRouter& view,
                            const localroute::LayoutConfig& cfg,
                            const std::vector<localroute::Rect>& ext_obstacles,
                            EditPayload& cmd,
                            localroute::LayoutResult& layout_res,
                            const Commit& commit) {
  // Rejected deltas have not reached the worker or undo history. Try the
  // nearest axial translations first, then one full clearance; never move
  // the fixed obstacles or loosen route constraints.
  const double step =
      cfg.grid_snap > 0.0 && std::isfinite(cfg.grid_snap) ? cfg.grid_snap : 1.0;
  const double clearance =
      std::max(2.0 * cfg.obstacle_buffer, cfg.corridor_end_clearance);
  const double reach = std::ceil(clearance / step) * step;
  const auto shift = [&](double dx, double dy) {
    const auto move = [=](localroute::Rect& r) {
      r = {r.l + dx, r.t + dy, r.r + dx, r.b + dy};
    };
    for (auto& kv : cmd.after_rects) move(kv.second);
    if (auto* arr = cmd.auto_arrange()) {
      for (auto& kv : arr->layout_annotation_rects) move(kv.second.second);
    }
    for (auto& kv : layout_res.layered_routes) {
      for (auto& pt : kv.second) {
        pt.x += dx;
        pt.y += dy;
      }
    }
  };
  const auto clear = [&] {
    for (const auto& kv : cmd.after_rects) {
      for (const auto& obs : ext_obstacles) {
        if (kv.second.Intersects(obs)) return false;
      }
    }
    return true;
  };
  const auto try_axis = [&](double distance) {
    for (auto offset :
         {localroute::Point{-distance, 0.0}, localroute::Point{distance, 0.0},
          localroute::Point{0.0, -distance},
          localroute::Point{0.0, distance}}) {
      shift(offset.x, offset.y);
      if (clear() && CanPublishLayout(view, cmd, layout_res) && commit()) {
        return true;
      }
      shift(-offset.x, -offset.y);
    }
    return false;
  };
  return try_axis(step) || (reach > step && try_axis(reach));
}

}  // namespace

std::vector<localroute::Id> CanvasWidget::AutoRouteSelection() {
  if (GuardCanvasLocked()) return {};
  std::vector<localroute::Id> targets;
  const auto& view = ActiveView();
  for (localroute::Id cid : interaction_.selection.highlighted_conns) {
    if (view.all_conns().count(cid)) targets.push_back(cid);
  }
  for (localroute::Id bid : interaction_.selection.blocks) {
    for (localroute::Id cid : view.adjacent_conns(bid)) targets.push_back(cid);
  }
  if (targets.empty()) return {};
  std::sort(targets.begin(), targets.end());
  targets.erase(std::unique(targets.begin(), targets.end()), targets.end());

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kModifyRoutes;
  const auto& prev_routes = view.all_routes();
  for (localroute::Id cid : targets) {
    if (const auto it = prev_routes.find(cid); it != prev_routes.end()) {
      cmd.before_routes.emplace_back(cid, it->second);
    }
  }
  QElapsedTimer timer;
  timer.start();
  std::vector<localroute::Id> changed;
  if (mode_ == RouteMode::kSync && sync_router_) {
    changed = sync_router_->AutoRouteConnectors(targets);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    changed = async_router_->AutoRouteConnectors(targets);
    EnsureAsyncTimerRunning();
  }
  render_state_.metrics.route_time_ms =
      static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(render_state_.metrics.route_time_ms);
  const auto& new_routes = ActiveView().all_routes();
  for (localroute::Id cid : changed) {
    if (const auto it = new_routes.find(cid); it != new_routes.end()) {
      cmd.after_routes.emplace_back(cid, it->second);
    }
  }
  if (!cmd.before_routes.empty() && !cmd.after_routes.empty()) {
    PushEditPayload(std::move(cmd), QStringLiteral("Auto-route Lines"));
  }
  interaction_.selection.has_last_signal_click = false;
  interaction_.selection.last_signal_click_conn_id = 0;
  UpdateRouteCacheForIds(changed);
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  return changed;
}

void CanvasWidget::ApplyLayoutVisuals(const EditPayload& cmd, bool is_redo) {
  const auto* arr = cmd.auto_arrange();
  if (!arr) return;
  for (const auto& pose : arr->layout_poses) {
    if (auto* vis = canvas_model_.FindBlock(pose.id)) {
      if (pose.before_flipped != pose.after_flipped) {
        vis->flipped = is_redo ? pose.after_flipped : pose.before_flipped;
      }
      if (pose.before_turns != pose.after_turns) {
        vis->quarter_turns = is_redo ? pose.after_turns : pose.before_turns;
      }
      scene_.pages.content_preview_cache.erase(pose.id);
    }
  }
  for (auto& ann : canvas_model_.annotations()) {
    const auto it = arr->layout_annotation_rects.find(ann.id);
    if (it != arr->layout_annotation_rects.end()) {
      ann.rect = is_redo ? it->second.second : it->second.first;
    }
  }
  for (localroute::Id id : arr->layout_cleared_diagonals) {
    if (auto* signal = canvas_model_.FindSignal(id)) {
      signal->is_diagonal_manual = !is_redo;
    }
  }
}

// 自动排版在主线程同步计算（见 ADR-0004）：
// 大于 500 块时收紧交叉扫描轮次，达到 1000 块启用等待光标，
// 局部选中模式关闭 respect_areas 并经 RetryBoundaryPlacement 保护外连线。
void CanvasWidget::ArrangeSystemAutomatically() {
  if (GuardCanvasLocked()) return;
  if (interaction_.pointer.drag_kind != DragKind::kNone) CommitActiveDrag();
  const auto& view = ActiveView();
  const auto& all_blocks = view.all_blocks();
  if (all_blocks.empty()) return;

  const bool partial_mode = interaction_.selection.blocks.size() >= 2;
  const std::size_t scope_count =
      partial_mode ? interaction_.selection.blocks.size() : all_blocks.size();
  localroute::LayoutConfig cfg = interaction_config_.auto_layout;
  cfg.corridor_end_clearance =
      std::max({cfg.corridor_end_clearance, view.config().pin_stub,
                view.config().min_dst_stub, view.config().buffer});
  cfg.obstacle_buffer = view.config().buffer;
  if (scope_count > 500) {
    cfg.max_crossing_sweeps = std::min(cfg.max_crossing_sweeps, 4);
  }
  if (partial_mode) {
    cfg.respect_areas = false;
  }

  struct WaitCursorGuard {
    bool active = false;
    explicit WaitCursorGuard(bool enable) : active(enable) {
      if (active) QApplication::setOverrideCursor(Qt::WaitCursor);
    }
    ~WaitCursorGuard() {
      if (active) QApplication::restoreOverrideCursor();
    }
  };
  WaitCursorGuard wait_guard(scope_count >= 1000);

  std::unordered_map<localroute::Id, localroute::Block> input_blocks;
  std::unordered_map<localroute::Id, localroute::Conn> input_conns;
  std::unordered_map<localroute::Id, localroute::BlockLayoutHint> hints;
  std::unordered_set<localroute::Id> target_ids;

  if (partial_mode) {
    for (localroute::Id id : interaction_.selection.blocks) {
      if (all_blocks.count(id)) {
        target_ids.insert(id);
      }
    }
  } else {
    for (const auto& entry : all_blocks) {
      target_ids.insert(entry.first);
    }
  }
  if (target_ids.empty()) return;

  const QFont default_name_font(QStringLiteral("Arial"), 9);
  const QFontMetricsF default_name_fm(default_name_font);
  auto compute_label_pads = [&](localroute::Id id,
                                const CanvasBlockState* visual,
                                const std::vector<localroute::Pin>& pins,
                                double blk_w,
                                localroute::BlockLayoutHint* hint) {
    if (!visual || visual->name.empty() ||
        !canvas_model_.BlockShouldShowName(id, false, false)) {
      return;
    }
    const QString name_text = QString::fromUtf8(visual->name.c_str());
    double adv = 0.0;
    double fh = 0.0;
    if (!visual->font_family.empty()) {
      QFont custom_font(QString::fromUtf8(visual->font_family.c_str()), 9);
      QFontMetricsF fm(custom_font);
      adv = fm.horizontalAdvance(name_text);
      fh = fm.height();
    } else {
      adv = default_name_fm.horizontalAdvance(name_text);
      fh = default_name_fm.height();
    }
    const double tw = std::max(12.0, adv) + 8.0;
    const double th = std::max(12.0, fh) + 6.0;
    const double max_unselected_w = std::max(blk_w + 28.0, 88.0);
    const double disp_tw = std::min(tw, max_unselected_w + 8.0);
    const double h_overhang = std::max(0.0, 0.5 * (disp_tw - blk_w));
    const NamePlacement eff_placement =
        ResolveEffectiveNamePlacement(visual->name_placement, pins);
    switch (eff_placement) {
      case NamePlacement::kAbove:
        hint->label_top_pad = th;
        hint->label_left_pad = std::max(hint->label_left_pad, h_overhang);
        hint->label_right_pad = std::max(hint->label_right_pad, h_overhang);
        break;
      case NamePlacement::kBelow:
        hint->label_bottom_pad = th;
        if (ShouldOffsetBelowLabelFromDownPin(visual->name_placement, pins)) {
          const double r_ext = std::max(0.0, 6.0 + disp_tw - 0.5 * blk_w);
          hint->label_right_pad = std::max(hint->label_right_pad, r_ext);
        } else {
          hint->label_left_pad = std::max(hint->label_left_pad, h_overhang);
          hint->label_right_pad = std::max(hint->label_right_pad, h_overhang);
        }
        break;
      case NamePlacement::kLeft:
        hint->label_left_pad = tw + 4.0;
        break;
      case NamePlacement::kRight:
        hint->label_right_pad = tw + 4.0;
        break;
    }
  };

  for (localroute::Id id : target_ids) {
    const localroute::Block& blk = all_blocks.at(id);
    input_blocks.emplace(id, blk);
    const CanvasBlockState* vis = canvas_model_.FindBlock(id);
    localroute::BlockLayoutHint h;
    h.has_orig_pos = true;
    h.orig_center_y = (blk.rect.t + blk.rect.b) * 0.5;
    if (vis) {
      h.pin_to_left_boundary = (vis->kind == BlockKind::kInport ||
                                vis->kind == BlockKind::kInBusElement);
      h.pin_to_right_boundary = (vis->kind == BlockKind::kOutport ||
                                 vis->kind == BlockKind::kOutBusElement);
      h.locked = (vis->kind == BlockKind::kObstacle && blk.pins.empty());
      h.is_flipped = vis->flipped;
      h.electrical_role = InferElectricalRole(*vis);
      h.is_busbar = (vis->kind == BlockKind::kBusbar ||
                     vis->shape == BlockShape::kBusbar ||
                     h.electrical_role == localroute::ElectricalRole::kBusbar);
      h.is_physical =
          (vis->kind == BlockKind::kPhysicalComponent || h.is_busbar ||
           (vis->kind == BlockKind::kSubsystem &&
            vis->domain != PhysicalDomain::kNone));
      h.physical_domain = ToLayoutPhysicalDomain(vis->domain);
      h.secondary_physical_domain =
          ToLayoutPhysicalDomain(vis->secondary_domain);
      h.quarter_turns = ((vis->quarter_turns % 4) + 4) % 4;
      h.allow_busbar_resize = vis->busbar_auto_resize;
      h.allow_busbar_pin_slide = true;
      h.min_busbar_span = 56.0;
      h.busbar_pin_spacing = cfg.sld_busbar_pin_spacing;
      h.voltage_level_kv = vis->voltage_level_kv;
      h.substation_group_id = vis->substation_group_id;
      const bool is_substation_box =
          (vis->kind == BlockKind::kSubsystem &&
           std::min(blk.rect.r - blk.rect.l, blk.rect.b - blk.rect.t) >= 64.0);
      h.orientation_locked =
          h.locked || is_substation_box ||
          (vis->kind == BlockKind::kSubsystem && blk.pins.size() > 2) ||
          (vis->domain != PhysicalDomain::kNone &&
           vis->secondary_domain != PhysicalDomain::kNone) ||
          h.electrical_role == localroute::ElectricalRole::kGroundRef ||
          h.electrical_role == localroute::ElectricalRole::kPowerRail;
      h.allow_port_side_reassign =
          (vis->kind == BlockKind::kSubsystem &&
           vis->domain != PhysicalDomain::kNone && !h.locked &&
           !vis->opaque_mask && (is_substation_box || blk.pins.size() >= 3));
      const std::uint8_t cur_pose_bit = static_cast<std::uint8_t>(
          1u << ((vis->flipped ? 4 : 0) + h.quarter_turns));
      h.allowed_orientations_mask =
          h.orientation_locked
              ? cur_pose_bit
              : (h.is_busbar
                     ? static_cast<std::uint8_t>(0x03u | cur_pose_bit)
                     : (h.is_physical
                            ? static_cast<std::uint8_t>(0x0Fu | cur_pose_bit)
                            : cur_pose_bit));
      const QString lower_name = QString::fromUtf8(vis->name.c_str()).toLower();
      h.is_state_or_delay = (vis->kind == BlockKind::kUnitDelay ||
                             lower_name.contains(QStringLiteral("delay")) ||
                             lower_name.contains(QStringLiteral("memory")));
      h.allow_auto_flip = !h.locked && !h.is_physical &&
                          !h.pin_to_left_boundary && !h.pin_to_right_boundary &&
                          ((vis->quarter_turns % 4) == 0) &&
                          vis->shape != BlockShape::kSubsystem &&
                          vis->shape != BlockShape::kModelReference;
      if (cfg.resize_to_fit_content && !h.is_busbar &&
          !vis->main_parameter.empty()) {
        const double pw = default_name_fm.horizontalAdvance(
            QString::fromUtf8(vis->main_parameter.c_str()));
        h.min_content_width = std::max(blk.rect.r - blk.rect.l, pw + 24.0);
      }
      compute_label_pads(id, vis, blk.pins,
                         std::max(1.0, blk.rect.r - blk.rect.l), &h);
    } else if (blk.pins.empty()) {
      h.locked = true;
      h.allow_auto_flip = false;
    }
    hints.emplace(id, h);
  }

  // Enable component orientation for busbar SLD graphs, reassignable physical
  // hub networks, or large Track B physical graphs so 2-port branches align
  // with their corridor direction.
  {
    std::size_t movable_physical_cnt = 0;
    bool enable_phys_rot = false;
    for (const auto& kv : hints) {
      if (kv.second.locked) continue;
      if (kv.second.is_physical) {
        ++movable_physical_cnt;
      }
      if ((cfg.enable_busbar_sld_layout && kv.second.is_busbar) ||
          kv.second.allow_port_side_reassign) {
        enable_phys_rot = true;
      }
    }
    if (enable_phys_rot || movable_physical_cnt > cfg.ladder_max_blocks) {
      cfg.auto_rotate_physical_components = true;
    }
  }

  // Tree-nested Area ownership (up to max_area_nesting_depth levels); partial
  // crossing overlaps still fall back flat in full-graph mode.
  std::unordered_set<localroute::Id> managed_area_ids;
  std::unordered_map<localroute::Id, localroute::Id> area_parent_map;
  if (!partial_mode && cfg.respect_areas) {
    std::vector<const CanvasAnnotation*> areas;
    for (const CanvasAnnotation& ann : canvas_model_.annotations()) {
      if (ann.kind == CanvasAnnotationKind::kArea) {
        areas.push_back(&ann);
      }
    }
    if (!areas.empty()) {
      std::unordered_map<localroute::Id, const CanvasAnnotation*> area_by_id;
      std::unordered_set<localroute::Id> non_empty_areas;
      for (const CanvasAnnotation* a : areas) {
        area_by_id.emplace(a->id, a);
      }
      auto rect_area = [](const localroute::Rect& r) -> double {
        return std::max(0.0, r.r - r.l) * std::max(0.0, r.b - r.t);
      };
      auto encloses = [&](const localroute::Rect& outer,
                          const localroute::Rect& inner) -> bool {
        return outer.l <= inner.l + 2.0 && outer.r >= inner.r - 2.0 &&
               outer.t <= inner.t + 2.0 && outer.b >= inner.b - 2.0 &&
               rect_area(outer) > rect_area(inner) + 1.0;
      };

      for (localroute::Id bid : target_ids) {
        auto& h = hints.at(bid);
        if (h.locked) continue;
        const localroute::Rect& br = all_blocks.at(bid).rect;
        const double cx = (br.l + br.r) * 0.5;
        const double cy = (br.t + br.b) * 0.5;
        const CanvasAnnotation* best = nullptr;
        double best_area = std::numeric_limits<double>::max();
        for (const CanvasAnnotation* a : areas) {
          if (cx >= a->rect.l && cx <= a->rect.r && cy >= a->rect.t &&
              cy <= a->rect.b) {
            const double area_sz = rect_area(a->rect);
            if (!best || area_sz < best_area ||
                (area_sz == best_area && a->id < best->id)) {
              best = a;
              best_area = area_sz;
            }
          }
        }
        if (best) {
          h.area_id = best->id;
          non_empty_areas.insert(best->id);
        }
      }

      // Discover parent container Areas for all active inner Areas.
      std::unordered_set<localroute::Id> involved_areas = non_empty_areas;
      bool added = true;
      while (added) {
        added = false;
        std::vector<localroute::Id> cur_list(involved_areas.begin(),
                                             involved_areas.end());
        for (localroute::Id aid : cur_list) {
          if (area_parent_map.count(aid)) continue;
          const CanvasAnnotation* a_ptr = area_by_id.at(aid);
          const CanvasAnnotation* best_parent = nullptr;
          double best_area = std::numeric_limits<double>::max();
          for (const CanvasAnnotation* cand : areas) {
            if (cand->id == aid) continue;
            if (encloses(cand->rect, a_ptr->rect)) {
              const double ca = rect_area(cand->rect);
              if (!best_parent || ca < best_area ||
                  (ca == best_area && cand->id < best_parent->id)) {
                best_parent = cand;
                best_area = ca;
              }
            }
          }
          if (best_parent) {
            area_parent_map.emplace(aid, best_parent->id);
            if (involved_areas.insert(best_parent->id).second) {
              added = true;
            }
          }
        }
      }

      // Check only pairs that neither nest nor enclose for partial overlaps.
      auto is_ancestor = [&](localroute::Id anc, localroute::Id desc) -> bool {
        localroute::Id cur = desc;
        for (int hop = 0; hop < 16 && cur != 0; ++hop) {
          if (cur == anc) return true;
          const auto pit = area_parent_map.find(cur);
          cur = (pit != area_parent_map.end()) ? pit->second : 0;
        }
        return false;
      };

      std::unordered_set<localroute::Id> conflicting_areas;
      std::vector<localroute::Id> active_list(involved_areas.begin(),
                                              involved_areas.end());
      for (std::size_t i = 0; i < active_list.size(); ++i) {
        const localroute::Id ia = active_list[i];
        const localroute::Rect& ra = area_by_id.at(ia)->rect;
        for (std::size_t j = i + 1; j < active_list.size(); ++j) {
          const localroute::Id ib = active_list[j];
          const localroute::Rect& rb = area_by_id.at(ib)->rect;
          if (!ra.Intersects(rb)) continue;
          if (is_ancestor(ia, ib) || is_ancestor(ib, ia)) continue;
          conflicting_areas.insert(ia);
          conflicting_areas.insert(ib);
        }
      }
      if (!conflicting_areas.empty()) {
        for (localroute::Id aid : active_list) {
          for (localroute::Id ca : conflicting_areas) {
            if (is_ancestor(ca, aid)) {
              conflicting_areas.insert(aid);
              break;
            }
          }
        }
        for (auto& kv : hints) {
          if (conflicting_areas.count(kv.second.area_id)) {
            kv.second.area_id = 0;
            kv.second.parent_area_id = 0;
          }
        }
        for (localroute::Id ca : conflicting_areas) {
          area_parent_map.erase(ca);
        }
      }
      for (localroute::Id aid : active_list) {
        if (!conflicting_areas.count(aid)) {
          managed_area_ids.insert(aid);
        }
      }
      for (auto& kv : hints) {
        if (kv.second.area_id != 0) {
          const auto pit = area_parent_map.find(kv.second.area_id);
          kv.second.parent_area_id =
              (pit != area_parent_map.end()) ? pit->second : 0;
        }
      }
    }
  }

  std::vector<localroute::Id> affected_conns;
  if (partial_mode) {
    std::unordered_set<localroute::Id> seen_cids;
    for (localroute::Id bid : target_ids) {
      for (localroute::Id cid : view.adjacent_conns(bid)) {
        if (seen_cids.insert(cid).second) {
          affected_conns.push_back(cid);
        }
      }
    }
    std::sort(affected_conns.begin(), affected_conns.end());
    for (localroute::Id cid : affected_conns) {
      const localroute::Conn& c = view.all_conns().at(cid);
      if (target_ids.count(c.src) && target_ids.count(c.dst)) {
        input_conns.emplace(cid, c);
      }
    }
  } else {
    input_conns = view.all_conns();
    affected_conns.reserve(input_conns.size());
    for (const auto& entry : input_conns) {
      affected_conns.push_back(entry.first);
    }
    std::sort(affected_conns.begin(), affected_conns.end());
  }

  std::unordered_map<localroute::Id, localroute::EdgeLayoutHint> edge_hints;
  for (const auto& entry : input_conns) {
    const CanvasSignalState* sv = canvas_model_.FindSignal(entry.first);
    if (!sv) {
      continue;
    }
    localroute::EdgeLayoutHint eh;
    eh.is_physical = (sv->type == SignalType::kPhysical);
    eh.physical_domain = ToLayoutPhysicalDomain(sv->domain);
    if (eh.is_physical &&
        eh.physical_domain == localroute::LayoutPhysicalDomain::kElectrical) {
      eh.phase_index = InferPhaseIndex(sv->name);
    }
    if (!sv->name.empty()) {
      const QString sname = QString::fromUtf8(sv->name.c_str());
      eh.label_width =
          std::max(16.0, default_name_fm.horizontalAdvance(sname) + 16.0);
      eh.label_height = std::max(12.0, default_name_fm.height() + 4.0);
    }
    if (!sv->name.empty() || eh.is_physical ||
        eh.physical_domain != localroute::LayoutPhysicalDomain::kNone) {
      edge_hints.emplace(entry.first, eh);
    }
  }

  QElapsedTimer timer;
  timer.start();
  localroute::LayoutResult layout_res = localroute::ComputeAutoLayout(
      input_blocks, input_conns, hints, cfg, edge_hints, area_parent_map);
  if (layout_res.skipped_by_quality_gate) {
    emit StatusMessageRequested(
        QStringLiteral("当前布局已较规整，自动排版改善不足 5%，已保持原布局"));
    return;
  }
  if (layout_res.skipped_due_to_budget) {
    emit StatusMessageRequested(QStringLiteral(
        "布局节点/跨层虚节点超过预算上限，请框选局部子图执行自动排版"));
    return;
  }
  if (layout_res.block_rects.empty()) {
    emit StatusMessageRequested(
        QStringLiteral("当前范围内没有可自动排版的未锁定模块"));
    return;
  }

  // Partial-mode 2-tier fixed-obstacle overlap avoidance (Tier 1 nearest rigid
  // shift; Tier 2 dense per-block avoidance keeping external blocks fixed).
  std::vector<localroute::Rect> ext_obstacles;
  if (partial_mode) {
    for (const auto& entry : all_blocks) {
      const auto hit = hints.find(entry.first);
      const bool is_locked_selected =
          (hit != hints.end() && hit->second.locked);
      if (!target_ids.count(entry.first) || is_locked_selected) {
        ext_obstacles.push_back(entry.second.rect);
      }
    }
    for (const CanvasAnnotation& ann : canvas_model_.annotations()) {
      if (ann.kind != CanvasAnnotationKind::kArea) continue;
      bool owns_selected = false;
      for (const auto& kv : layout_res.block_rects) {
        const localroute::Rect& orig_r = all_blocks.at(kv.first).rect;
        const double cx = (orig_r.l + orig_r.r) * 0.5;
        const double cy = (orig_r.t + orig_r.b) * 0.5;
        if (cx >= ann.rect.l && cx <= ann.rect.r && cy >= ann.rect.t &&
            cy <= ann.rect.b) {
          owns_selected = true;
          break;
        }
      }
      if (!owns_selected) {
        ext_obstacles.push_back(ann.rect);
      }
    }
    (void)localroute::ResolvePartialLayoutAgainstFixedObstacles(
        &layout_res.block_rects, &layout_res.layered_routes, ext_obstacles,
        cfg);
  }

  EditPayload cmd = EditPayload::MakeAutoArrange();
  auto* arr = cmd.auto_arrange();
  cmd.after_rects = std::move(layout_res.block_rects);
  cmd.before_rects.reserve(cmd.after_rects.size());
  std::unordered_map<localroute::Id, std::pair<double, double>> block_deltas;
  block_deltas.reserve(cmd.after_rects.size());
  for (const auto& kv : cmd.after_rects) {
    const localroute::Rect& old_r = all_blocks.at(kv.first).rect;
    cmd.before_rects.emplace_back(kv.first, old_r);
    block_deltas.emplace(
        kv.first, std::make_pair(kv.second.l - old_r.l, kv.second.t - old_r.t));
  }

  {
    struct VisualPoseDelta {
      bool has_flip = false;
      bool flipped = false;
      bool has_qt = false;
      int quarter_turns = 0;
    };
    std::unordered_map<localroute::Id, VisualPoseDelta> pose_deltas;
    std::vector<localroute::Id> pose_ids;
    for (const auto& fs : layout_res.block_flipped_states) {
      auto [it, inserted] = pose_deltas.emplace(fs.first, VisualPoseDelta{});
      if (inserted) {
        pose_ids.push_back(fs.first);
      }
      it->second.has_flip = true;
      it->second.flipped = fs.second;
    }
    for (const auto& qt : layout_res.block_quarter_turns) {
      auto [it, inserted] = pose_deltas.emplace(qt.first, VisualPoseDelta{});
      if (inserted) {
        pose_ids.push_back(qt.first);
      }
      it->second.has_qt = true;
      it->second.quarter_turns = ((qt.second % 4) + 4) % 4;
    }
    std::sort(pose_ids.begin(), pose_ids.end());
    for (localroute::Id bid : pose_ids) {
      if (const auto* vis = canvas_model_.FindBlock(bid)) {
        const VisualPoseDelta& pd = pose_deltas.at(bid);
        const bool flipped = pd.has_flip ? pd.flipped : vis->flipped;
        const int turns = pd.has_qt ? pd.quarter_turns : vis->quarter_turns;
        if (flipped != vis->flipped || turns != vis->quarter_turns) {
          arr->layout_poses.push_back(
              {bid, vis->flipped, flipped, vis->quarter_turns, turns});
        }
      }
    }
  }
  for (const auto& pu : layout_res.block_updated_pins) {
    const auto bit = all_blocks.find(pu.first);
    if (bit != all_blocks.end()) {
      arr->before_block_pins.emplace_back(pu.first, bit->second.pins);
      arr->after_block_pins.emplace_back(pu.first, pu.second);
    }
  }

  auto record_rect = [&](const CanvasAnnotation& ann, localroute::Rect r) {
    const auto& old = ann.rect;
    // Even an initially stationary attachment must follow a boundary retry.
    if (partial_mode || old.l != r.l || old.t != r.t || old.r != r.r ||
        old.b != r.b) {
      arr->layout_annotation_rects.emplace(ann.id, std::make_pair(old, r));
    }
  };
  std::unordered_map<localroute::Id, localroute::Rect> area_rect_map;
  for (const auto& akv : layout_res.area_rects) {
    if (managed_area_ids.count(akv.first)) {
      area_rect_map.emplace(akv.first, akv.second);
    }
  }
  std::unordered_map<localroute::Id, std::pair<double, double>> area_deltas;
  for (const auto& ann : canvas_model_.annotations()) {
    if (ann.kind != CanvasAnnotationKind::kArea) continue;
    const auto ait = area_rect_map.find(ann.id);
    if (ait == area_rect_map.end()) continue;
    const double old_cx = (ann.rect.l + ann.rect.r) * 0.5;
    const double old_cy = (ann.rect.t + ann.rect.b) * 0.5;
    const double new_cx = (ait->second.l + ait->second.r) * 0.5;
    const double new_cy = (ait->second.t + ait->second.b) * 0.5;
    area_deltas.emplace(ann.id,
                        std::make_pair(new_cx - old_cx, new_cy - old_cy));
    record_rect(ann, ait->second);
  }
  for (const auto& ann : canvas_model_.annotations()) {
    if (ann.kind == CanvasAnnotationKind::kArea) continue;
    auto follow = [&](localroute::Id id, const auto& deltas) {
      if (!id) return false;
      const auto it = deltas.find(id);
      if (it == deltas.end()) return false;
      const auto& [dx, dy] = it->second;
      const auto& r = ann.rect;
      record_rect(ann, {r.l + dx, r.t + dy, r.r + dx, r.b + dy});
      return true;
    };
    for (const auto& ac : ann.connectors) {
      if (follow(ac.target_block_id, block_deltas) ||
          follow(ac.target_area_id, area_deltas)) {
        break;
      }
    }
  }

  if (!CanPublishLayout(view, cmd, layout_res)) {
    emit StatusMessageRequested(
        QStringLiteral("自动排版结果超出画布范围或无效，已保留原布局"));
    return;
  }

  std::unordered_set<localroute::Id> all_fallback_set(
      layout_res.fallback_route_conns.begin(),
      layout_res.fallback_route_conns.end());
  std::unordered_set<localroute::Id> layered_conn_set;
  layered_conn_set.reserve(layout_res.layered_routes.size());
  for (const auto& rkv : layout_res.layered_routes) {
    layered_conn_set.insert(rkv.first);
  }
  for (localroute::Id cid : affected_conns) {
    if (!layered_conn_set.count(cid)) {
      all_fallback_set.insert(cid);
    }
  }
  std::vector<localroute::Id> all_fallback(all_fallback_set.begin(),
                                           all_fallback_set.end());
  std::sort(all_fallback.begin(), all_fallback.end());

  std::unordered_map<localroute::Id, localroute::Route> pre_routes;
  if (!partial_mode || view.all_conns().size() <= 4000) {
    pre_routes = view.all_routes();
  } else {
    for (localroute::Id cid : affected_conns) {
      const auto it = view.all_routes().find(cid);
      if (it != view.all_routes().end()) pre_routes.emplace(cid, it->second);
    }
  }
  // Protect live edges crossing the actual movable set (including a locked
  // member of the selection). A pre-existing failed edge must not veto a fix.
  std::vector<localroute::Id> require_valid;
  if (partial_mode) {
    for (localroute::Id cid : affected_conns) {
      const auto& conn = view.all_conns().at(cid);
      const auto it = pre_routes.find(cid);
      if (block_deltas.count(conn.src) != block_deltas.count(conn.dst) &&
          it != pre_routes.end() &&
          it->second.status == localroute::Status::kValid) {
        require_valid.push_back(cid);
      }
    }
  }
  std::vector<localroute::Id> routed_ids;
  const auto commit = [&] {
    const auto apply = [&](auto& router) {
      return router.ApplyLayeredLayoutAndFallback(
          cmd.after_rects, arr->after_block_pins, layout_res.layered_routes,
          all_fallback, layout_res.primary_route_method,
          &layout_res.route_methods, require_valid);
    };
    routed_ids = mode_ == RouteMode::kSync ? apply(*sync_router_)
                                           : apply(*async_router_);
    return require_valid.empty() || !routed_ids.empty();
  };
  if (!commit() && !RetryBoundaryPlacement(view, cfg, ext_obstacles, cmd,
                                           layout_res, commit)) {
    emit StatusMessageRequested(
        QStringLiteral("局部排版会使外连线失效，已保留原布局"));
    return;
  }

  const auto& post_routes = view.all_routes();
  for (localroute::Id cid : routed_ids) {
    if (const auto pit = pre_routes.find(cid); pit != pre_routes.end()) {
      cmd.before_routes.emplace_back(cid, std::move(pit->second));
    }
    if (const auto nit = post_routes.find(cid); nit != post_routes.end()) {
      cmd.after_routes.emplace_back(cid, nit->second);
    }
    const auto* signal = canvas_model_.FindSignal(cid);
    if (signal && signal->is_diagonal_manual) {
      arr->layout_cleared_diagonals.push_back(cid);
    }
  }
  const bool changed = LayoutChangesDocument(cmd);
  if (changed) ApplyLayoutVisuals(cmd, /*is_redo=*/true);

  render_state_.metrics.route_time_ms =
      static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(render_state_.metrics.route_time_ms);
  if (!changed) {
    // A no-op push would discard redo and mark a clean stack as dirty.
    emit StatusChanged();
    emit StatusMessageRequested(
        QStringLiteral("布局未变化，已保留撤销和重做历史"));
    return;
  }
  SyncAttachedDanglingSignals();
  RebuildRouteCache();
  PushEditPayload(std::move(cmd), QStringLiteral("Auto Arrange"));
  RefreshWorldBounds();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  emit HierarchyChanged();
  if (!partial_mode && target_ids.size() >= 1500) {
    emit StatusMessageRequested(
        QStringLiteral(
            "已完成 %1 个模块自动排版；单页模块较多，建议将高内聚模块归入 Area "
            "或子系统以提升可读性")
            .arg(target_ids.size()));
  }
}
