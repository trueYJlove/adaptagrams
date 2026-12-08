#include <QApplication>
#include <QColorDialog>
#include <QContextMenuEvent>
#include <QCursor>
#include <QDragEnterEvent>
#include <QDragLeaveEvent>
#include <QDragMoveEvent>
#include <QDropEvent>
#include <QFocusEvent>
#include <QInputDialog>
#include <QKeyEvent>
#include <QMenu>
#include <QMimeData>
#include <QMouseEvent>
#include <QMoveEvent>
#include <QNativeGestureEvent>
#include <QShowEvent>
#include <QWheelEvent>
#include <QtGlobal>
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "canvas/core/config_service.h"
#include "canvas_cursors.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas_geometry;

void CanvasWidget::AddSubsystemEdgePort(localroute::Id block_id, PinSide side,
                                        double fraction) {
  if (GuardSimulationEditLocked()) return;
  const CanvasBlockState* bv = canvas_model_.FindBlock(block_id);
  if (!bv || bv->has_mask || bv->protected_or_unloaded_model) return;
  const auto& view = ActiveView();
  const auto bit = view.all_blocks().find(block_id);
  if (bit == view.all_blocks().end()) return;
  const localroute::Block old_blk = bit->second;
  std::vector<localroute::Pin> new_pins = old_blk.pins;

  localroute::Id next_pid = 500;
  for (const localroute::Pin& p : new_pins) {
    next_pid = std::max(next_pid, p.id + 1);
  }
  localroute::Pin added;
  added.id = next_pid;
  if (side == PinSide::kLeft) {
    added.x = 0.0;
    added.y = std::clamp(fraction, 0.1, 0.9);
    added.dirs = localroute::kLeft;
  } else if (side == PinSide::kRight) {
    added.x = 1.0;
    added.y = std::clamp(fraction, 0.1, 0.9);
    added.dirs = localroute::kRight;
  } else if (side == PinSide::kTop) {
    added.x = std::clamp(fraction, 0.1, 0.9);
    added.y = 0.0;
    added.dirs = localroute::kUp;
  } else {
    added.x = std::clamp(fraction, 0.1, 0.9);
    added.y = 1.0;
    added.dirs = localroute::kDown;
  }
  new_pins.push_back(added);

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kUpdatePins;
  cmd.pin_block_id = block_id;
  cmd.old_rect = old_blk.rect;
  cmd.new_rect = old_blk.rect;
  cmd.old_pins = old_blk.pins;
  cmd.new_pins = new_pins;

  if (mode_ == RouteMode::kSync && sync_router_) {
    (void)sync_router_->UpdateBlockPins(block_id, old_blk.rect, new_pins);
    UpdateRouteCacheForIds(sync_router_->RerouteAffected({block_id}));
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    UpdateRouteCacheForIds(
        async_router_->UpdateBlockPins(block_id, old_blk.rect, new_pins));
  }
  PushEditPayload(std::move(cmd), QStringLiteral("Add Subsystem Port"));
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::UpdateSubsystemPortMove(const QPointF& screen_pos) {
  const auto& view = ActiveView();
  if (!view.all_blocks().count(move_port_block_id_)) return;
  const localroute::Block& blk = view.block(move_port_block_id_);
  const QPointF w = ScreenToWorld(screen_pos);
  const double dl = std::abs(w.x() - blk.rect.l);
  const double dr = std::abs(w.x() - blk.rect.r);
  const double dt = std::abs(w.y() - blk.rect.t);
  const double db = std::abs(w.y() - blk.rect.b);
  const double m = std::min({dl, dr, dt, db});
  std::vector<localroute::Pin> pins = blk.pins;
  for (localroute::Pin& p : pins) {
    if (p.id != move_port_pin_id_) continue;
    const double fx = std::clamp((w.x() - blk.rect.l) / std::max(1.0, blk.rect.r - blk.rect.l), 0.1, 0.9);
    const double fy = std::clamp((w.y() - blk.rect.t) / std::max(1.0, blk.rect.b - blk.rect.t), 0.1, 0.9);
    if (m == dl) { p.x = 0.0; p.y = fy; p.dirs = localroute::kLeft; }
    else if (m == dr) { p.x = 1.0; p.y = fy; p.dirs = localroute::kRight; }
    else if (m == dt) { p.x = fx; p.y = 0.0; p.dirs = localroute::kUp; }
    else { p.x = fx; p.y = 1.0; p.dirs = localroute::kDown; }
    break;
  }
  if (mode_ == RouteMode::kSync && sync_router_) {
    (void)sync_router_->UpdateBlockPins(move_port_block_id_, blk.rect, pins);
    UpdateRouteCacheForIds(sync_router_->RerouteAffected({move_port_block_id_}));
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    UpdateRouteCacheForIds(
        async_router_->UpdateBlockPins(move_port_block_id_, blk.rect, pins));
  }
  update();
}

void CanvasWidget::FinishSubsystemPortMove() {
  drag_kind_ = DragKind::kNone;
  const auto& view = ActiveView();
  if (view.all_blocks().count(move_port_block_id_)) {
    std::vector<localroute::Pin> sorted =
        view.block(move_port_block_id_).pins;
    auto side_rank = [](const localroute::Pin& p) {
      if (p.dirs & localroute::kLeft) return 0;
      if (p.dirs & localroute::kRight) return 1;
      if (p.dirs & localroute::kUp) return 2;
      return 3;
    };
    std::stable_sort(sorted.begin(), sorted.end(),
                     [&](const localroute::Pin& a, const localroute::Pin& b) {
                       const int ra = side_rank(a);
                       const int rb = side_rank(b);
                       if (ra != rb) return ra < rb;
                       if (ra <= 1) return a.y < b.y;
                       return a.x < b.x;
                     });
    const localroute::Rect br = view.block(move_port_block_id_).rect;
    if (mode_ == RouteMode::kSync && sync_router_) {
      (void)sync_router_->UpdateBlockPins(move_port_block_id_, br, sorted);
      UpdateRouteCacheForIds(
          sync_router_->RerouteAffected({move_port_block_id_}));
    } else if (mode_ == RouteMode::kAsync && async_router_) {
      UpdateRouteCacheForIds(
          async_router_->UpdateBlockPins(move_port_block_id_, br, sorted));
    }

    EditPayload cmd;
    cmd.kind = EditPayload::Kind::kUpdatePins;
    cmd.pin_block_id = move_port_block_id_;
    cmd.old_rect = br;
    cmd.new_rect = br;
    cmd.old_pins = move_port_old_pins_;
    cmd.new_pins = sorted;
    if (CanvasBlockState* bv = canvas_model_.FindBlock(move_port_block_id_)) {
      cmd.old_block_visual = *bv;
      std::unordered_map<localroute::Id, PortElementLabel> by_pin;
      for (const PortElementLabel& pl : bv->port_labels) {
        by_pin.emplace(pl.pin_id, pl);
      }
      bv->port_labels.clear();
      int in_ord = 0;
      int out_ord = 0;
      for (const localroute::Pin& p : sorted) {
        const bool is_in = IsInputPinSide(ClassifyPinSide(p));
        const int ord = is_in ? ++in_ord : ++out_ord;
        const auto it = by_pin.find(p.id);
        if (it != by_pin.end()) {
          bv->port_labels.push_back(it->second);
        } else {
          const std::string def =
              (is_in ? "In" : "Out") + std::to_string(ord);
          bv->port_labels.push_back({p.id, def, def, true});
        }
      }
      cmd.new_block_visual = *bv;
      cmd.has_block_visual = true;
    }
    PushEditPayload(std::move(cmd), QStringLiteral("Move Subsystem Port"));
  }
  move_port_old_pins_.clear();
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::ShowBreakpointsDialog() {
  BreakpointsListDialog dlg(this);
  auto refresh = [&]() {
    std::vector<BreakpointsListDialog::Entry> entries;
    for (const auto& kv : ActiveView().all_conns()) {
      const CanvasSignalState* s = canvas_model_.FindSignal(kv.first);
      if (s && s->breakpoint != BreakpointState::kNone) {
        const QString lbl = s->name.empty()
                                ? QString("Signal #%1").arg(kv.first)
                                : QString::fromUtf8(s->name.c_str());
        entries.push_back({kv.first, lbl, s->breakpoint, s->breakpoint_hit});
      }
    }
    dlg.Populate(entries);
  };
  refresh();
  connect(&dlg, &BreakpointsListDialog::SignalHighlighted, this,
          [this](localroute::Id cid) {
            bp_highlight_conn_id_ = cid;
            update();
          });
  connect(&dlg, &BreakpointsListDialog::BreakpointStateChanged, this,
          [&](localroute::Id cid, BreakpointState st) {
            canvas_model_.EnsureSignal(cid).breakpoint = st;
            refresh();
            update();
          });
  connect(&dlg, &BreakpointsListDialog::StepDebugRequested, this,
          [&](int kind) {
            StepDebugSimulation(kind == 1);
            refresh();
          });
  dlg.exec();
  bp_highlight_conn_id_ = 0;
  update();
}

void CanvasWidget::StepDebugSimulation(bool /*step_in*/) {
  std::vector<localroute::Id> bp_conns;
  for (const auto& kv : ActiveView().all_conns()) {
    const CanvasSignalState* s = canvas_model_.FindSignal(kv.first);
    if (s && s->breakpoint == BreakpointState::kEnabled) {
      bp_conns.push_back(kv.first);
    }
  }
  if (bp_conns.empty()) return;
  std::sort(bp_conns.begin(), bp_conns.end());
  int cur_idx = -1;
  for (int i = 0; i < static_cast<int>(bp_conns.size()); ++i) {
    if (canvas_model_.EnsureSignal(bp_conns[static_cast<std::size_t>(i)])
            .breakpoint_hit) {
      cur_idx = i;
      canvas_model_.EnsureSignal(bp_conns[static_cast<std::size_t>(i)])
          .breakpoint_hit = false;
    }
  }
  const int next_idx = (cur_idx + 1) % static_cast<int>(bp_conns.size());
  const localroute::Id hit_cid = bp_conns[static_cast<std::size_t>(next_idx)];
  canvas_model_.EnsureSignal(hit_cid).breakpoint_hit = true;
  compilation_visual_preview_enabled_ = true;
  update();
}

void CanvasWidget::ShowViewmarksMenu(const QPoint& global_pos) {
  auto load_personal_viewmarks = []() -> std::vector<Viewmark> {
    std::vector<Viewmark> out;
    auto settings = canvas::core::ConfigService::CreateSettings();
    const int n = settings->beginReadArray(QStringLiteral("personal_viewmarks"));
    for (int i = 0; i < n; ++i) {
      settings->setArrayIndex(i);
      Viewmark vm;
      vm.id = settings->value(QStringLiteral("id")).toString().toStdString();
      vm.name = settings->value(QStringLiteral("name")).toString().toStdString();
      vm.is_model = false;
      vm.page_id = static_cast<localroute::Id>(
          settings->value(QStringLiteral("page_id")).toULongLong());
      for (const QVariant& v :
           settings->value(QStringLiteral("stack")).toList()) {
        vm.navigation_stack.push_back(
            static_cast<localroute::Id>(v.toULongLong()));
      }
      vm.zoom = settings->value(QStringLiteral("zoom"), 1.0).toDouble();
      vm.pan_x = settings->value(QStringLiteral("pan_x"), 0.0).toDouble();
      vm.pan_y = settings->value(QStringLiteral("pan_y"), 0.0).toDouble();
      if (!vm.name.empty()) out.push_back(std::move(vm));
    }
    settings->endArray();
    return out;
  };
  auto save_personal_viewmarks = [](const std::vector<Viewmark>& vms) {
    auto settings = canvas::core::ConfigService::CreateSettings();
    settings->beginWriteArray(QStringLiteral("personal_viewmarks"),
                              static_cast<int>(vms.size()));
    for (int i = 0; i < static_cast<int>(vms.size()); ++i) {
      const Viewmark& vm = vms[static_cast<std::size_t>(i)];
      settings->setArrayIndex(i);
      settings->setValue(QStringLiteral("id"), QString::fromStdString(vm.id));
      settings->setValue(QStringLiteral("name"), QString::fromStdString(vm.name));
      settings->setValue(QStringLiteral("page_id"),
                         static_cast<qulonglong>(vm.page_id));
      QVariantList st;
      for (localroute::Id pid : vm.navigation_stack) {
        st.append(static_cast<qulonglong>(pid));
      }
      settings->setValue(QStringLiteral("stack"), st);
      settings->setValue(QStringLiteral("zoom"), vm.zoom);
      settings->setValue(QStringLiteral("pan_x"), vm.pan_x);
      settings->setValue(QStringLiteral("pan_y"), vm.pan_y);
    }
    settings->endArray();
  };

  QMenu menu(this);
  QAction* open_gallery = menu.addAction("Open Viewmarks Gallery...");
  menu.addSeparator();
  QAction* add_personal = menu.addAction("Viewmark This View (Personal)");
  QAction* add_model = menu.addAction("Viewmark This View (Model)");
  menu.addSeparator();
  std::vector<Viewmark> personal_vms = load_personal_viewmarks();
  std::vector<Viewmark> combined;
  combined.reserve(personal_vms.size() + viewmarks_.size());
  combined.insert(combined.end(), personal_vms.begin(), personal_vms.end());
  combined.insert(combined.end(), viewmarks_.begin(), viewmarks_.end());
  std::vector<std::pair<QAction*, std::size_t>> jump_actions;
  for (std::size_t i = 0; i < combined.size(); ++i) {
    const Viewmark& vm = combined[i];
    QAction* a = menu.addAction(
        QString("%1  %2").arg(
            vm.is_model ? QStringLiteral("[Model]")
                        : QStringLiteral("[Personal]"),
            QString::fromUtf8(vm.name.c_str())));
    jump_actions.emplace_back(a, i);
  }
  QAction* chosen = menu.exec(global_pos);
  if (!chosen) return;
  if (chosen == open_gallery) {
    OpenViewmarksGallery();
    return;
  }
  if (chosen == add_personal || chosen == add_model) {
    bool ok = false;
    const QString name = QInputDialog::getText(
        this, QStringLiteral("New Viewmark"), QStringLiteral("Viewmark name:"),
        QLineEdit::Normal,
        QString("View %1").arg(combined.size() + 1), &ok);
    if (ok && !name.trimmed().isEmpty()) {
      Viewmark vm;
      vm.id = std::to_string(combined.size() + 1);
      vm.name = name.trimmed().toUtf8().toStdString();
      vm.is_model = (chosen == add_model);
      vm.page_id = current_page_id_;
      vm.navigation_stack = navigation_stack_;
      vm.zoom = zoom_;
      vm.pan_x = pan_offset_.x();
      vm.pan_y = pan_offset_.y();
      if (vm.is_model) {
        viewmarks_.push_back(std::move(vm));
      } else {
        personal_vms.push_back(std::move(vm));
        save_personal_viewmarks(personal_vms);
      }
    }
    return;
  }
  for (const auto& pair : jump_actions) {
    if (pair.first == chosen) {
      const Viewmark& vm = combined[pair.second];
      if (vm.page_id != current_page_id_) {
        SaveCurrentPage();
        const auto page_it = saved_pages_.find(vm.page_id);
        if (page_it == saved_pages_.end()) {
          return;
        }
        navigation_stack_ = vm.navigation_stack;
        current_page_id_ = vm.page_id;
        ActivatePage(*page_it->second);
        emit BreadcrumbChanged(BuildBreadcrumb());
      }
      zoom_ = std::clamp(vm.zoom, interaction_config_.minimum_zoom,
                         interaction_config_.maximum_zoom);
      pan_offset_ = QPointF(vm.pan_x, vm.pan_y);
      UpdateViewportPriority();
      SyncActionBarOverlay();
      update();
      emit StatusChanged();
      break;
    }
  }
}

