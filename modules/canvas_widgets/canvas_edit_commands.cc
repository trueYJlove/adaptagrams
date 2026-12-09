#include "canvas_widget.h"

#include <QApplication>
#include <QBuffer>
#include <QClipboard>
#include <QDateTime>
#include <QDebug>
#include <QLineEdit>
#include <QFontMetricsF>
#include <QMenu>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QScreen>
#include <QtGlobal>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <initializer_list>
#include <exception>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "canvas_geometry.h"
#include "interaction_config.h"
#include "localroute/electrical_layout.h"
#include "localroute/layered_layout.h"

using namespace canvas_geometry;

using canvas_widget_detail::MakeDemoConfig;

namespace {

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
        (i + 1 < tokens.size() &&
         (tok == "three" || tok == "3") && tokens[i + 1] == "phase")) {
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

}  // namespace

std::vector<localroute::Id> CanvasWidget::AutoRouteSelection() {
  if (GuardCanvasLocked()) return {};
  std::vector<localroute::Id> targets;
  const auto& view = ActiveView();
  for (localroute::Id cid : highlighted_conns_) {
    if (view.all_conns().count(cid)) targets.push_back(cid);
  }
  for (localroute::Id bid : selected_blocks_) {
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
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  const auto& new_routes = ActiveView().all_routes();
  for (localroute::Id cid : changed) {
    if (const auto it = new_routes.find(cid); it != new_routes.end()) {
      cmd.after_routes.emplace_back(cid, it->second);
    }
  }
  if (!cmd.before_routes.empty() && !cmd.after_routes.empty()) {
    PushEditPayload(std::move(cmd), QStringLiteral("Auto-route Lines"));
  }
  has_last_signal_click_ = false;
  last_signal_click_conn_id_ = 0;
  UpdateRouteCacheForIds(changed);
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  return changed;
}

void CanvasWidget::ArrangeSystemAutomatically() {
  if (GuardCanvasLocked()) return;
  if (drag_kind_ != DragKind::kNone) CommitActiveDrag();
  const auto& view = ActiveView();
  const auto& all_blocks = view.all_blocks();
  if (all_blocks.empty()) return;

  const bool partial_mode = selected_blocks_.size() >= 2;
  const std::size_t scope_count =
      partial_mode ? selected_blocks_.size() : all_blocks.size();
  localroute::LayoutConfig cfg = interaction_config_.auto_layout;
  cfg.corridor_end_clearance = std::max(
      {cfg.corridor_end_clearance, view.config().pin_stub,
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
    for (localroute::Id id : selected_blocks_) {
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
    switch (visual->name_placement) {
      case NamePlacement::kAbove:
        hint->label_top_pad = th;
        hint->label_left_pad = std::max(hint->label_left_pad, h_overhang);
        hint->label_right_pad = std::max(hint->label_right_pad, h_overhang);
        break;
      case NamePlacement::kBelow:
        hint->label_bottom_pad = th;
        hint->label_left_pad = std::max(hint->label_left_pad, h_overhang);
        hint->label_right_pad = std::max(hint->label_right_pad, h_overhang);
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
      h.is_physical = (vis->kind == BlockKind::kPhysicalComponent || h.is_busbar ||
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
          h.locked ||
          is_substation_box ||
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
      const QString lower_name =
          QString::fromUtf8(vis->name.c_str()).toLower();
      h.is_state_or_delay = (vis->kind == BlockKind::kUnitDelay ||
                             lower_name.contains(QStringLiteral("delay")) ||
                             lower_name.contains(QStringLiteral("memory")));
      h.allow_auto_flip =
          !h.locked && !h.is_physical && !h.pin_to_left_boundary &&
          !h.pin_to_right_boundary && ((vis->quarter_turns % 4) == 0) &&
          vis->shape != BlockShape::kSubsystem &&
          vis->shape != BlockShape::kModelReference;
      if (cfg.resize_to_fit_content && !h.is_busbar &&
          !vis->main_parameter.empty()) {
        const double pw = default_name_fm.horizontalAdvance(
            QString::fromUtf8(vis->main_parameter.c_str()));
        h.min_content_width =
            std::max(blk.rect.r - blk.rect.l, pw + 24.0);
      }
      compute_label_pads(id, vis, std::max(1.0, blk.rect.r - blk.rect.l), &h);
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
    emit StatusMessageRequested(QStringLiteral(
        "当前布局已较规整，自动排版改善不足 5%，已保持原布局"));
    return;
  }
  if (layout_res.skipped_due_to_budget) {
    emit StatusMessageRequested(
        QStringLiteral("布局节点/跨层虚节点超过预算上限，请框选局部子图执行自动排版"));
    return;
  }
  if (layout_res.block_rects.empty()) {
    emit StatusMessageRequested(
        QStringLiteral("当前范围内没有可自动排版的未锁定模块"));
    return;
  }

  // Partial-mode 2-tier fixed-obstacle overlap avoidance (Tier 1 nearest rigid
  // shift; Tier 2 dense per-block avoidance keeping external blocks fixed).
  if (partial_mode) {
    std::vector<localroute::Rect> ext_obstacles;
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
        &layout_res.block_rects, &layout_res.layered_routes, ext_obstacles, cfg);
  }

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kAutoArrange;
  cmd.after_rects = std::move(layout_res.block_rects);
  cmd.before_rects.reserve(cmd.after_rects.size());
  std::unordered_map<localroute::Id, localroute::Rect> after_rect_map;
  after_rect_map.reserve(cmd.after_rects.size());
  std::unordered_map<localroute::Id, std::pair<double, double>> block_deltas;
  block_deltas.reserve(cmd.after_rects.size());
  for (const auto& kv : cmd.after_rects) {
    const localroute::Rect& old_r = all_blocks.at(kv.first).rect;
    cmd.before_rects.emplace_back(kv.first, old_r);
    after_rect_map.emplace(kv.first, kv.second);
    block_deltas.emplace(kv.first,
                         std::make_pair(kv.second.l - old_r.l,
                                        kv.second.t - old_r.t));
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
      if (CanvasBlockState* vis = canvas_model_.FindBlock(bid)) {
        const VisualPoseDelta& pd = pose_deltas.at(bid);
        cmd.block_visuals.emplace_back(bid, *vis);
        if (pd.has_flip) {
          vis->flipped = pd.flipped;
        }
        if (pd.has_qt) {
          vis->quarter_turns = pd.quarter_turns;
        }
        cmd.after_block_visuals.emplace_back(bid, *vis);
        content_preview_cache_.erase(bid);
      }
    }
  }
  for (const auto& pu : layout_res.block_updated_pins) {
    const auto bit = all_blocks.find(pu.first);
    if (bit != all_blocks.end()) {
      cmd.before_block_pins.emplace_back(pu.first, bit->second.pins);
      cmd.after_block_pins.emplace_back(pu.first, pu.second);
    }
  }

  cmd.before_annotations = canvas_model_.annotations();
  cmd.after_annotations = cmd.before_annotations;
  std::unordered_map<localroute::Id, localroute::Rect> area_rect_map;
  for (const auto& akv : layout_res.area_rects) {
    if (managed_area_ids.count(akv.first)) {
      area_rect_map.emplace(akv.first, akv.second);
    }
  }
  std::unordered_map<localroute::Id, std::pair<double, double>> area_deltas;
  for (CanvasAnnotation& ann : cmd.after_annotations) {
    if (ann.kind == CanvasAnnotationKind::kArea) {
      const auto ait = area_rect_map.find(ann.id);
      if (ait != area_rect_map.end()) {
        const double old_cx = (ann.rect.l + ann.rect.r) * 0.5;
        const double old_cy = (ann.rect.t + ann.rect.b) * 0.5;
        const double new_cx = (ait->second.l + ait->second.r) * 0.5;
        const double new_cy = (ait->second.t + ait->second.b) * 0.5;
        area_deltas.emplace(
            ann.id, std::make_pair(new_cx - old_cx, new_cy - old_cy));
        ann.rect = ait->second;
      }
    }
  }
  for (CanvasAnnotation& ann : cmd.after_annotations) {
    if (ann.kind == CanvasAnnotationKind::kArea) {
      continue;
    }
    for (const canvas::core::AnnotationConnector& ac : ann.connectors) {
      if (ac.target_block_id != 0) {
        const auto dit = block_deltas.find(ac.target_block_id);
        if (dit != block_deltas.end()) {
          ann.rect.l += dit->second.first;
          ann.rect.r += dit->second.first;
          ann.rect.t += dit->second.second;
          ann.rect.b += dit->second.second;
          break;
        }
      }
      if (ac.target_area_id != 0) {
        const auto adit = area_deltas.find(ac.target_area_id);
        if (adit != area_deltas.end()) {
          ann.rect.l += adit->second.first;
          ann.rect.r += adit->second.first;
          ann.rect.t += adit->second.second;
          ann.rect.b += adit->second.second;
          break;
        }
      }
    }
  }
  canvas_model_.annotations() = cmd.after_annotations;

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

  if (mode_ == RouteMode::kSync && sync_router_) {
    std::unordered_map<localroute::Id, localroute::Route> pre_routes;
    if (!partial_mode || view.all_conns().size() <= 4000) {
      pre_routes = sync_router_->all_routes();
    } else {
      for (localroute::Id cid : affected_conns) {
        if (const auto rit = sync_router_->all_routes().find(cid);
            rit != sync_router_->all_routes().end()) {
          pre_routes.emplace(cid, rit->second);
        }
      }
    }
    for (const auto& pk : cmd.after_block_pins) {
      const auto arit = after_rect_map.find(pk.first);
      const localroute::Rect target_r =
          (arit != after_rect_map.end()) ? arit->second
                                         : sync_router_->block(pk.first).rect;
      (void)sync_router_->UpdateBlockPins(pk.first, target_r, pk.second);
    }
    sync_router_->MoveBlocksBatch(cmd.after_rects);
    const std::vector<localroute::Id> rejected =
        sync_router_->ApplyLayeredRoutesBatch(layout_res.layered_routes,
                                              layout_res.primary_route_method,
                                              &layout_res.route_methods);
    if (!rejected.empty()) {
      all_fallback_set.insert(rejected.begin(), rejected.end());
      all_fallback.assign(all_fallback_set.begin(), all_fallback_set.end());
      std::sort(all_fallback.begin(), all_fallback.end());
    }
    std::unordered_set<localroute::Id> union_ids(layered_conn_set.begin(),
                                                 layered_conn_set.end());
    if (!all_fallback.empty()) {
      const std::vector<localroute::Id> fb_changed =
          sync_router_->AutoRouteConnectors(all_fallback);
      union_ids.insert(all_fallback.begin(), all_fallback.end());
      union_ids.insert(fb_changed.begin(), fb_changed.end());
    }
    std::vector<localroute::Id> routed_ids(union_ids.begin(), union_ids.end());
    std::sort(routed_ids.begin(), routed_ids.end());

    const auto& post_routes = sync_router_->all_routes();
    for (localroute::Id cid : routed_ids) {
      if (const auto pit = pre_routes.find(cid); pit != pre_routes.end()) {
        cmd.before_routes.emplace_back(cid, pit->second);
      }
      if (const auto nit = post_routes.find(cid); nit != post_routes.end()) {
        cmd.after_routes.emplace_back(cid, nit->second);
      }
      if (CanvasSignalState* sv = canvas_model_.FindSignal(cid)) {
        cmd.signal_visuals.emplace_back(cid, *sv);
        if (sv->is_diagonal_manual) {
          sv->is_diagonal_manual = false;
        }
        cmd.after_signal_visuals.emplace_back(cid, *sv);
      }
    }
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    std::unordered_map<localroute::Id, localroute::Route> pre_routes;
    if (!partial_mode || view.all_conns().size() <= 4000) {
      pre_routes = async_router_->view().all_routes();
    } else {
      for (localroute::Id cid : affected_conns) {
        if (const auto rit = async_router_->view().all_routes().find(cid);
            rit != async_router_->view().all_routes().end()) {
          pre_routes.emplace(cid, rit->second);
        }
      }
    }
    const std::vector<localroute::Id> routed_ids =
        async_router_->ApplyLayeredLayoutAndFallback(
            cmd.after_rects, cmd.after_block_pins, layout_res.layered_routes,
            all_fallback, layout_res.primary_route_method,
            &layout_res.route_methods);
    const auto& post_routes = async_router_->view().all_routes();
    for (localroute::Id cid : routed_ids) {
      if (const auto pit = pre_routes.find(cid); pit != pre_routes.end()) {
        cmd.before_routes.emplace_back(cid, pit->second);
      }
      if (const auto nit = post_routes.find(cid); nit != post_routes.end()) {
        cmd.after_routes.emplace_back(cid, nit->second);
      }
      if (CanvasSignalState* sv = canvas_model_.FindSignal(cid)) {
        cmd.signal_visuals.emplace_back(cid, *sv);
        if (sv->is_diagonal_manual) {
          sv->is_diagonal_manual = false;
        }
        cmd.after_signal_visuals.emplace_back(cid, *sv);
      }
    }
  }

  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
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
        QStringLiteral("已完成 %1 个模块自动排版；单页模块较多，建议将高内聚模块归入 Area 或子系统以提升可读性")
            .arg(target_ids.size()));
  }
}

bool CanvasWidget::ExportViewportSvg(const QString& path) const {
  if (path.isEmpty()) return false;
  try {
    std::vector<localroute::Id> hi(highlighted_conns_.begin(),
                                   highlighted_conns_.end());
    ActiveView().ExportRegionToSvg(path.toStdString(), WorldViewportRect(), hi);
    return true;
  } catch (const std::exception& error) {
    qWarning() << "SVG export failed:" << path << error.what();
    return false;
  } catch (...) {
    qWarning() << "SVG export failed:" << path;
    return false;
  }
}

bool CanvasWidget::Undo() {
  if (GuardCanvasLocked()) return false;
  if (drag_kind_ != DragKind::kNone) CommitActiveDrag();
  if (!undo_stack_ || !undo_stack_->canUndo()) return false;
  undo_stack_->undo();
  return true;
}

bool CanvasWidget::Redo() {
  if (GuardCanvasLocked()) return false;
  if (drag_kind_ != DragKind::kNone) CommitActiveDrag();
  if (!undo_stack_ || !undo_stack_->canRedo()) return false;
  undo_stack_->redo();
  return true;
}

void CanvasWidget::ApplyEditPayload(const EditPayload& cmd, bool is_redo) {
  QElapsedTimer timer;
  timer.start();
  const auto& view = ActiveView();

  switch (cmd.kind) {
    case EditPayload::Kind::kMoveBlocks: {
      const auto& rects = is_redo ? cmd.after_rects : cmd.before_rects;
      std::vector<std::pair<localroute::Id, localroute::Rect>> live;
      for (const auto& kv : rects) {
        if (view.all_blocks().count(kv.first)) live.push_back(kv);
      }
      ApplyBlockMovesDelta(live);
      if (!is_redo) {
        for (const localroute::Conn& conn : cmd.added_conns) {
          if (ActiveView().all_conns().count(conn.id)) {
            highlighted_conns_.erase(conn.id);
            RemoveConnectorIncremental(conn.id);
          }
        }
        if (cmd.pin_block_id != 0 &&
            ActiveView().all_blocks().count(cmd.pin_block_id)) {
          const localroute::Rect cur_r =
              ActiveView().block(cmd.pin_block_id).rect;
          if (mode_ == RouteMode::kSync && sync_router_) {
            (void)sync_router_->UpdateBlockPins(cmd.pin_block_id, cur_r,
                                                cmd.old_pins);
          } else if (mode_ == RouteMode::kAsync && async_router_) {
            (void)async_router_->UpdateBlockPins(cmd.pin_block_id, cur_r,
                                                 cmd.old_pins);
          }
          if (cmd.has_block_visual) {
            canvas_model_.EnsureBlock(cmd.pin_block_id,
                                      cmd.old_block_visual.name) =
                cmd.old_block_visual;
            content_preview_cache_.erase(cmd.pin_block_id);
          }
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.RemoveDanglingSignal(d.id);
        }
        for (const auto& v : cmd.signal_visuals) {
          canvas_model_.EnsureSignal(v.first) = v.second;
        }
        for (const localroute::Conn& conn : cmd.conns) {
          if (!ActiveView().all_conns().count(conn.id)) {
            const auto saved = std::find_if(
                cmd.before_routes.begin(), cmd.before_routes.end(),
                [&](const auto& r) { return r.first == conn.id; });
            AddConnectorIncremental(
                conn, saved == cmd.before_routes.end() ? nullptr : &saved->second);
          }
        }
        RestoreRoutesBatch(cmd.before_routes);
      } else {
        for (const localroute::Conn& conn : cmd.conns) {
          if (ActiveView().all_conns().count(conn.id)) {
            highlighted_conns_.erase(conn.id);
            RemoveConnectorIncremental(conn.id);
          }
        }
        if (cmd.pin_block_id != 0 &&
            ActiveView().all_blocks().count(cmd.pin_block_id)) {
          const localroute::Rect cur_r =
              ActiveView().block(cmd.pin_block_id).rect;
          if (mode_ == RouteMode::kSync && sync_router_) {
            (void)sync_router_->UpdateBlockPins(cmd.pin_block_id, cur_r,
                                                cmd.new_pins);
          } else if (mode_ == RouteMode::kAsync && async_router_) {
            (void)async_router_->UpdateBlockPins(cmd.pin_block_id, cur_r,
                                                 cmd.new_pins);
          }
          if (cmd.has_block_visual) {
            canvas_model_.EnsureBlock(cmd.pin_block_id,
                                      cmd.new_block_visual.name) =
                cmd.new_block_visual;
            content_preview_cache_.erase(cmd.pin_block_id);
          }
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.AddDanglingSignal(d);
        }
        for (const auto& v : cmd.added_signal_visuals) {
          canvas_model_.EnsureSignal(v.first) = v.second;
        }
        for (const localroute::Conn& conn : cmd.added_conns) {
          if (!ActiveView().all_conns().count(conn.id)) {
            const auto saved = std::find_if(
                cmd.after_routes.begin(), cmd.after_routes.end(),
                [&](const auto& r) { return r.first == conn.id; });
            AddConnectorIncremental(
                conn, (saved == cmd.after_routes.end() ||
                       saved->second.status == localroute::Status::kPending)
                          ? nullptr
                          : &saved->second);
          }
        }
        RestoreRoutesBatch(cmd.after_routes);
      }
      if (mode_ == RouteMode::kAsync && async_router_) async_router_->Settle();
  SyncAttachedDanglingSignals();
      if (!cmd.before_annotations.empty() || !cmd.after_annotations.empty()) {
        canvas_model_.annotations() =
            is_redo ? cmd.after_annotations : cmd.before_annotations;
      }
      break;
    }
    case EditPayload::Kind::kAddItems: {
      if (!is_redo) {
        for (const auto& c : cmd.conns) {
          highlighted_conns_.erase(c.id);
          RemoveConnectorIncremental(c.id);
        }
        for (const auto& b : cmd.blocks) {
          selected_blocks_.erase(b.id);
          RemoveBlockIncremental(b.id);
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.RemoveDanglingSignal(d.id);
        }
      } else {
        for (const auto& v : cmd.block_visuals) {
          canvas_model_.EnsureBlock(v.first, v.second.name) = v.second;
        }
        for (const auto& v : cmd.signal_visuals) {
          canvas_model_.EnsureSignal(v.first) = v.second;
        }
        for (const auto& b : cmd.blocks) AddBlockIncremental(b);
        std::unordered_map<localroute::Id, const localroute::Route*> saved;
        for (const auto& kv : cmd.after_routes) saved.emplace(kv.first, &kv.second);
        for (const auto& c : cmd.conns) {
          const auto sit = saved.find(c.id);
          AddConnectorIncremental(c, sit != saved.end() ? sit->second : nullptr);
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.AddDanglingSignal(d);
        }
      }
      break;
    }
    case EditPayload::Kind::kDeleteItems: {
      if (!is_redo) {
        for (const auto& v : cmd.block_visuals) {
          canvas_model_.EnsureBlock(v.first, v.second.name) = v.second;
        }
        for (const auto& v : cmd.signal_visuals) {
          canvas_model_.EnsureSignal(v.first) = v.second;
        }
        for (const auto& b : cmd.blocks) AddBlockIncremental(b);
        std::unordered_map<localroute::Id, const localroute::Route*> saved;
        for (const auto& kv : cmd.before_routes) saved.emplace(kv.first, &kv.second);
        for (const auto& c : cmd.conns) {
          const auto sit = saved.find(c.id);
          AddConnectorIncremental(c, sit != saved.end() ? sit->second : nullptr);
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.RemoveDanglingSignal(d.id);
        }
        for (const CanvasDanglingSignal& d : cmd.removed_dangling_signals) {
          canvas_model_.AddDanglingSignal(d);
        }
        canvas_model_.ClearHealingPrompts();
      } else {
        for (const auto& c : cmd.conns) {
          highlighted_conns_.erase(c.id);
          RemoveConnectorIncremental(c.id);
        }
        for (const auto& b : cmd.blocks) {
          selected_blocks_.erase(b.id);
          RemoveBlockIncremental(b.id);
        }
        for (const CanvasDanglingSignal& d : cmd.removed_dangling_signals) {
          selected_dangling_ids_.erase(d.id);
          canvas_model_.RemoveDanglingSignal(d.id);
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.AddDanglingSignal(d);
        }
        if (cmd.blocks.size() == 1 && !cmd.dangling_signals.empty()) {
          const localroute::Block& deleted_blk = cmd.blocks.front();
          const localroute::Point gap_center{
              (deleted_blk.rect.l + deleted_blk.rect.r) * 0.5,
              (deleted_blk.rect.t + deleted_blk.rect.b) * 0.5};
          std::vector<localroute::Conn> incoming;
          std::vector<localroute::Conn> outgoing;
          for (const localroute::Conn& c : cmd.conns) {
            if (c.dst == deleted_blk.id && c.src != deleted_blk.id) {
              incoming.push_back(c);
            }
            if (c.src == deleted_blk.id && c.dst != deleted_blk.id) {
              outgoing.push_back(c);
            }
          }
          std::unordered_set<localroute::Id> used_stubs;
          const std::size_t pair_count =
              std::min(incoming.size(), outgoing.size());
          auto& stubs = canvas_model_.dangling_signals();
          for (std::size_t i = 0; i < pair_count; ++i) {
            const CanvasDanglingSignal* stub_in = nullptr;
            const CanvasDanglingSignal* stub_out = nullptr;
            for (const CanvasDanglingSignal& d : stubs) {
              if (used_stubs.count(d.id)) continue;
              if (d.is_output_free_end &&
                  d.attached_block_id == incoming[i].src &&
                  d.attached_pin_id == incoming[i].sp && !stub_in) {
                stub_in = &d;
              } else if (!d.is_output_free_end &&
                         d.attached_block_id == outgoing[i].dst &&
                         d.attached_pin_id == outgoing[i].dp && !stub_out &&
                         (!stub_in || d.id != stub_in->id)) {
                stub_out = &d;
              }
            }
            if (!stub_in || !stub_out) continue;
            used_stubs.insert(stub_in->id);
            used_stubs.insert(stub_out->id);
            HealingPair hp;
            hp.id = next_healing_id_++;
            hp.stub_in_id = stub_in->id;
            hp.stub_out_id = stub_out->id;
            hp.src_block = incoming[i].src;
            hp.src_pin = incoming[i].sp;
            hp.dst_block = outgoing[i].dst;
            hp.dst_pin = outgoing[i].dp;
            hp.gap_center = gap_center;
            hp.visual = stub_in->visual;
            canvas_model_.healing_pairs().push_back(std::move(hp));
          }
        }
      }
      if (!cmd.before_annotations.empty() || !cmd.after_annotations.empty()) {
        canvas_model_.annotations() =
            is_redo ? cmd.after_annotations : cmd.before_annotations;
      }
      RefreshViewmarksValidity();
      break;
    }
    case EditPayload::Kind::kUpdatePins: {
      if (view.all_blocks().count(cmd.pin_block_id)) {
        const auto& rect_target = is_redo ? cmd.new_rect : cmd.old_rect;
        const auto& pins_target = is_redo ? cmd.new_pins : cmd.old_pins;
        std::vector<localroute::Id> surviving;
        if (mode_ == RouteMode::kSync && sync_router_) {
          surviving = sync_router_->UpdateBlockPins(cmd.pin_block_id,
                                                    rect_target, pins_target);
          if (is_redo) {
            const auto ch = sync_router_->RerouteAffected({cmd.pin_block_id});
            UpdateRouteCacheForIds(ch);
          }
        } else if (mode_ == RouteMode::kAsync && async_router_) {
          surviving = async_router_->UpdateBlockPins(cmd.pin_block_id,
                                                     rect_target, pins_target);
          UpdateRouteCacheForIds(surviving);
        }
        if (!is_redo) {
          std::unordered_map<localroute::Id, const localroute::Route*> saved;
          for (const auto& kv : cmd.before_routes) saved.emplace(kv.first, &kv.second);
          for (const auto& v : cmd.signal_visuals) {
            canvas_model_.EnsureSignal(v.first) = v.second;
          }
          for (const auto& c : cmd.conns) {
            const auto sit = saved.find(c.id);
            AddConnectorIncremental(c, sit != saved.end() ? sit->second : nullptr);
          }
          for (localroute::Id cid : surviving) {
            if (const auto sit = saved.find(cid);
                sit != saved.end() &&
                sit->second->status != localroute::Status::kPending &&
                !sit->second->points.empty()) {
              if (mode_ == RouteMode::kSync && sync_router_) {
                sync_router_->RestoreRoute(cid, *sit->second);
              } else if (mode_ == RouteMode::kAsync && async_router_) {
                async_router_->RestoreRoute(cid, *sit->second);
              }
            }
          }
          if (mode_ == RouteMode::kSync && sync_router_ && !surviving.empty()) {
            std::vector<localroute::Id> missing_or_pending;
            const auto& routes = sync_router_->all_routes();
            for (localroute::Id cid : surviving) {
              const auto rit = routes.find(cid);
              if (rit == routes.end() ||
                  rit->second.status == localroute::Status::kPending ||
                  rit->second.points.size() < 2) {
                missing_or_pending.push_back(cid);
              }
            }
            if (!missing_or_pending.empty()) {
              const auto ch =
                  sync_router_->AutoRouteConnectors(missing_or_pending);
              UpdateRouteCacheForIds(ch);
            }
          }
          UpdateRouteCacheForIds(surviving);
        } else {
          for (const auto& c : cmd.conns) {
            highlighted_conns_.erase(c.id);
            RemoveRouteCacheEntry(c.id);
            canvas_model_.RemoveSignal(c.id);
          }
          RestoreRoutesBatch(cmd.after_routes);
        }
        if (cmd.has_block_visual) {
          const auto& bv = is_redo ? cmd.new_block_visual : cmd.old_block_visual;
          canvas_model_.EnsureBlock(cmd.pin_block_id, bv.name) = bv;
          content_preview_cache_.erase(cmd.pin_block_id);
        }
      }
      break;
    }
    case EditPayload::Kind::kModifyRoutes: {
      const auto& visuals =
          is_redo ? cmd.added_signal_visuals : cmd.signal_visuals;
      for (const auto& v : visuals) {
        canvas_model_.EnsureSignal(v.first) = v.second;
      }
      if (!visuals.empty()) {
        InvalidateConnectionNetCache();
      }
      RestoreRoutesBatch(is_redo ? cmd.after_routes : cmd.before_routes);
      break;
    }
    case EditPayload::Kind::kEditText:
      ApplyTextEdit(cmd, is_redo);
      break;
    case EditPayload::Kind::kFormatBlocks: {
      const auto& list = is_redo ? cmd.after_block_visuals : cmd.block_visuals;
      for (const auto& kv : list) {
        canvas_model_.EnsureBlock(kv.first, kv.second.name) = kv.second;
      }
      break;
    }
    case EditPayload::Kind::kHealSignal: {
      if (!is_redo) {
        for (const auto& c : cmd.conns) RemoveConnectorIncremental(c.id);
        for (const auto& d : cmd.removed_dangling_signals) {
          canvas_model_.AddDanglingSignal(d);
        }
      } else {
        for (const auto& d : cmd.removed_dangling_signals) {
          canvas_model_.RemoveDanglingSignal(d.id);
        }
        for (const auto& v : cmd.signal_visuals) {
          canvas_model_.EnsureSignal(v.first) = v.second;
        }
        std::unordered_map<localroute::Id, const localroute::Route*> saved;
        for (const auto& kv : cmd.after_routes) saved.emplace(kv.first, &kv.second);
        for (const auto& c : cmd.conns) {
          const auto sit = saved.find(c.id);
          AddConnectorIncremental(c, sit != saved.end() ? sit->second : nullptr);
        }
      }
      break;
    }
    case EditPayload::Kind::kModifyAnnotations:
      canvas_model_.annotations() =
          is_redo ? cmd.after_annotations : cmd.before_annotations;
      break;
    case EditPayload::Kind::kCreateSubsystem:
      if (cmd.subsystem_page_id != 0) {
        auto& pages = canvas_model_.hierarchy();
        if (!is_redo) {
          saved_pages_.erase(cmd.subsystem_page_id);
          if (cmd.subsystem_page_id != current_page_id_) {
            page_undo_stacks_.erase(cmd.subsystem_page_id);
          }
          pages.erase(std::remove_if(pages.begin(), pages.end(),
                                     [id = cmd.subsystem_page_id](
                                         const HierarchyPage& item) {
                                       return item.parent_subsystem_id == id;
                                     }),
                      pages.end());
        } else if (cmd.subsystem_snapshot && cmd.subsystem_snapshot->router) {
          auto snap = std::make_unique<PageSnapshot>();
          snap->router = std::make_unique<localroute::LocalOrthogonalRouter>(
              cmd.subsystem_snapshot->router->Clone());
          snap->model = cmd.subsystem_snapshot->model;
          snap->mode = cmd.subsystem_snapshot->mode;
          snap->zoom = cmd.subsystem_snapshot->zoom;
          snap->pan_offset = cmd.subsystem_snapshot->pan_offset;
          snap->name = cmd.subsystem_snapshot->name;
          snap->parent_subsystem_id = cmd.subsystem_snapshot->parent_subsystem_id;
          snap->next_block_id = cmd.subsystem_snapshot->next_block_id;
          snap->next_conn_id = cmd.subsystem_snapshot->next_conn_id;
          snap->next_annotation_id = cmd.subsystem_snapshot->next_annotation_id;
          saved_pages_[cmd.subsystem_page_id] = std::move(snap);
          const bool has_page = std::any_of(
              pages.begin(), pages.end(),
              [id = cmd.subsystem_page_id](const HierarchyPage& item) {
                return item.parent_subsystem_id == id;
              });
          if (!has_page) {
            HierarchyPage entry;
            entry.name = cmd.subsystem_snapshot->name;
            entry.parent_subsystem_id = cmd.subsystem_page_id;
            pages.push_back(std::move(entry));
          }
        }
      }
      break;
    case EditPayload::Kind::kAutoArrange: {
      const auto& rects = is_redo ? cmd.after_rects : cmd.before_rects;
      const auto& routes = is_redo ? cmd.after_routes : cmd.before_routes;
      const auto& pin_updates =
          is_redo ? cmd.after_block_pins : cmd.before_block_pins;
      const auto& b_visuals =
          is_redo ? cmd.after_block_visuals : cmd.block_visuals;
      const auto& anns =
          is_redo ? cmd.after_annotations : cmd.before_annotations;
      const auto& sigs =
          is_redo ? cmd.after_signal_visuals : cmd.signal_visuals;
      std::vector<std::pair<localroute::Id, localroute::Rect>> live_rects;
      live_rects.reserve(rects.size());
      for (const auto& kv : rects) {
        if (view.all_blocks().count(kv.first)) {
          live_rects.push_back(kv);
        }
      }
      std::vector<std::pair<localroute::Id, std::vector<localroute::Pin>>>
          live_pins;
      live_pins.reserve(pin_updates.size());
      for (const auto& pk : pin_updates) {
        if (view.all_blocks().count(pk.first)) {
          live_pins.push_back(pk);
        }
      }
      std::vector<std::pair<localroute::Id, localroute::Route>> live_routes;
      live_routes.reserve(routes.size());
      for (const auto& kv : routes) {
        if (view.all_conns().count(kv.first)) {
          live_routes.push_back(kv);
        }
      }
      for (const auto& bv : b_visuals) {
        if (view.all_blocks().count(bv.first)) {
          canvas_model_.EnsureBlock(bv.first, bv.second.name) = bv.second;
          content_preview_cache_.erase(bv.first);
        }
      }
      if (mode_ == RouteMode::kSync && sync_router_) {
        for (const auto& pk : live_pins) {
          const localroute::Rect cur_r = sync_router_->block(pk.first).rect;
          (void)sync_router_->UpdateBlockPins(pk.first, cur_r, pk.second);
        }
        if (!live_rects.empty()) {
          sync_router_->MoveBlocksBatch(live_rects);
        }
        if (cmd.routes_pruned && live_routes.empty()) {
          sync_router_->RouteAllParallel(0, /*reset_user_modified=*/false);
        } else {
          RestoreRoutesBatch(live_routes);
        }
      } else if (mode_ == RouteMode::kAsync && async_router_) {
        if (cmd.routes_pruned && live_routes.empty()) {
          async_router_->ApplyLayoutBatch(live_rects, live_pins, {});
          async_router_->StartAll();
          EnsureAsyncTimerRunning();
        } else {
          async_router_->ApplyLayoutBatch(live_rects, live_pins, live_routes);
        }
      }
      canvas_model_.annotations() = anns;
      for (const auto& sv : sigs) {
        canvas_model_.EnsureSignal(sv.first) = sv.second;
      }
      SyncAttachedDanglingSignals();
      RebuildRouteCache();
      break;
    }
  }

  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  InvalidateMinimapCache(false);
  PruneStaleSelectionAndClickConnect();
  RefreshAfterIncrementalEdit();
  if (cmd.kind != EditPayload::Kind::kMoveBlocks &&
      cmd.kind != EditPayload::Kind::kModifyRoutes) {
    emit HierarchyChanged();
  }
}

void CanvasWidget::RouteAll() {
  if (drag_kind_ != DragKind::kNone) CommitActiveDrag();
  if (undo_stack_) undo_stack_->clear();
  QElapsedTimer timer;
  timer.start();
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->RouteAllParallel();
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->Prioritize(WorldViewportRect(),
                              std::vector<localroute::Id>(
                                  selected_blocks_.begin(),
                                  selected_blocks_.end()));
    async_router_->StartAll();
    EnsureAsyncTimerRunning();
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  has_last_signal_click_ = false;
  last_signal_click_conn_id_ = 0;
  RebuildRouteCache();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

