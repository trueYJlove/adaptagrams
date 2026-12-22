// Subsystem edge port editing, breakpoints dialog, viewmarks, and bus picker.
// Handles port-edge dragging, debug stepping, and bus selector output pins.
// See docs/guide/14_canvas_widgets_and_app.md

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

using namespace canvas::core;

using namespace canvas_geometry;

void CanvasWidget::AddSubsystemEdgePort(localroute::Id block_id, PinSide side,
                                        double fraction) {
  if (GuardCanvasLocked()) return;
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
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto rit = view.all_routes().find(cid);
    if (rit != view.all_routes().end()) {
      cmd.before_routes.emplace_back(cid, rit->second);
    }
  }

  if (mode_ == RouteMode::kSync && sync_router_) {
    (void)sync_router_->UpdateBlockPins(block_id, old_blk.rect, new_pins);
    UpdateRouteCacheForIds(sync_router_->RerouteAffected({block_id}));
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    const auto ch =
        async_router_->UpdateBlockPins(block_id, old_blk.rect, new_pins);
    async_router_->Settle();
    std::vector<localroute::Id> updated = ch;
    SafePollAsync(std::numeric_limits<std::size_t>::max(), &updated);
    UpdateRouteCacheForIds(updated);
    EnsureAsyncTimerRunning();
  }
  const auto& settled_routes = ActiveView().all_routes();
  for (const auto& br : cmd.before_routes) {
    const auto rit = settled_routes.find(br.first);
    if (rit != settled_routes.end() &&
        rit->second.status != localroute::Status::kPending) {
      cmd.after_routes.emplace_back(br.first, rit->second);
    }
  }
  PushEditPayload(std::move(cmd), QStringLiteral("Add Subsystem Port"));
  RefreshAfterIncrementalEdit();
}

namespace {

bool SamePin(const localroute::Pin& a, const localroute::Pin& b) {
  return a.id == b.id && a.x == b.x && a.y == b.y && a.dirs == b.dirs;
}

}  // namespace

void CanvasWidget::BeginSubsystemPortMove(localroute::Id block_id,
                                          localroute::Id pin_id,
                                          const QPointF& screen_pos) {
  active_gesture_.emplace<SubsystemPortMoveSession>(
      SubsystemPortMoveSession{block_id, pin_id, screen_pos, {}, {}, false});
  interaction_.pointer.drag_kind = DragKind::kMoveSubsystemPort;
  setCursor(Qt::CrossCursor);
}

void CanvasWidget::UpdateSubsystemPortMove(const QPointF& screen_pos) {
  auto* session_ptr = Gesture<SubsystemPortMoveSession>();
  if (!session_ptr) return;
  auto& session = *session_ptr;
  if (!session.previewed && screen_pos == session.press_screen) return;
  const auto& view = ActiveView();
  const auto block = view.all_blocks().find(session.block);
  if (block == view.all_blocks().end()) return;
  const localroute::Block& blk = block->second;
  const QPointF w = ScreenToWorld(screen_pos);
  const double dl = std::abs(w.x() - blk.rect.l);
  const double dr = std::abs(w.x() - blk.rect.r);
  const double dt = std::abs(w.y() - blk.rect.t);
  const double db = std::abs(w.y() - blk.rect.b);
  const double m = std::min({dl, dr, dt, db});
  std::vector<localroute::Pin> pins = blk.pins;
  for (localroute::Pin& p : pins) {
    if (p.id != session.pin) continue;
    const auto previous = p;
    const double fx = std::clamp(
        (w.x() - blk.rect.l) / std::max(1.0, blk.rect.r - blk.rect.l), 0.1,
        0.9);
    const double fy = std::clamp(
        (w.y() - blk.rect.t) / std::max(1.0, blk.rect.b - blk.rect.t), 0.1,
        0.9);
    if (screen_pos == session.press_screen) {
      // Releasing where the gesture began is not an edit, even when the
      // pointer was a few pixels outside the port center in its hit zone.
      const auto original = std::find_if(
          session.before_pins.begin(), session.before_pins.end(),
          [&](const localroute::Pin& pin) { return pin.id == session.pin; });
      if (original == session.before_pins.end()) return;
      p = *original;
    } else if (m == dl) {
      p.x = 0.0;
      p.y = fy;
      p.dirs = localroute::kLeft;
    } else if (m == dr) {
      p.x = 1.0;
      p.y = fy;
      p.dirs = localroute::kRight;
    } else if (m == dt) {
      p.x = fx;
      p.y = 0.0;
      p.dirs = localroute::kUp;
    } else {
      p.x = fx;
      p.y = 1.0;
      p.dirs = localroute::kDown;
    }
    if (SamePin(p, previous)) return;
    if (!session.previewed) {
      // Capture the current routes immediately before their first mutation.
      // A click with no movement need not copy any geometry.
      session.before_pins = blk.pins;
      for (const auto id : view.adjacent_conns(session.block)) {
        const auto it = view.all_routes().find(id);
        if (it != view.all_routes().end()) {
          session.before_routes.emplace_back(id, it->second);
        }
      }
      session.previewed = true;
    }
    PreviewSubsystemPortPins(session.block, blk.rect, pins);
    update();
    return;
  }
}

void CanvasWidget::PreviewSubsystemPortPins(
    localroute::Id block_id, localroute::Rect rect,
    const std::vector<localroute::Pin>& pins) {
  if (mode_ == RouteMode::kSync && sync_router_) {
    (void)sync_router_->UpdateBlockPins(block_id, rect, pins);
    UpdateRouteCacheForIds(sync_router_->RerouteAffected({block_id}));
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    UpdateRouteCacheForIds(
        async_router_->UpdateBlockPins(block_id, rect, pins));
    EnsureAsyncTimerRunning();
  }
}

void CanvasWidget::RestoreSubsystemPortMove(
    const SubsystemPortMoveSession& session) {
  const auto& blocks = ActiveView().all_blocks();
  const auto it = blocks.find(session.block);
  if (it == blocks.end()) return;
  if (!std::equal(it->second.pins.begin(), it->second.pins.end(),
                  session.before_pins.begin(), session.before_pins.end(),
                  SamePin)) {
    const auto rect = it->second.rect;
    if (mode_ == RouteMode::kSync && sync_router_) {
      (void)sync_router_->UpdateBlockPins(session.block, rect,
                                          session.before_pins);
    } else if (mode_ == RouteMode::kAsync && async_router_) {
      (void)async_router_->UpdateBlockPins(session.block, rect,
                                           session.before_pins);
    }
  }
  // Changing back to the original pins does not recover a hand-routed line.
  // Installing these routes also invalidates stale async work on those IDs.
  RestoreRoutesBatch(session.before_routes);
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::CancelSubsystemPortMove() {
  auto session = TakeGesture<SubsystemPortMoveSession>();
  interaction_.pointer.drag_button = Qt::NoButton;
  if (session && session->previewed) RestoreSubsystemPortMove(*session);
}

void CanvasWidget::FinishSubsystemPortMove() {
  interaction_.pointer.drag_kind = DragKind::kNone;
  interaction_.pointer.drag_button = Qt::NoButton;
  setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                               : Qt::ArrowCursor);
  auto session_opt = TakeGesture<SubsystemPortMoveSession>();
  if (!session_opt || !session_opt->previewed) return;
  auto session = std::move(*session_opt);
  const auto& view = ActiveView();
  const auto block = view.all_blocks().find(session.block);
  if (block != view.all_blocks().end()) {
    const auto& current_pins = block->second.pins;
    if (std::equal(current_pins.begin(), current_pins.end(),
                   session.before_pins.begin(), session.before_pins.end(),
                   SamePin)) {
      RestoreSubsystemPortMove(session);
      return;
    }
    std::vector<localroute::Pin> sorted = current_pins;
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
    const localroute::Rect br = block->second.rect;
    EditPayload cmd;
    cmd.kind = EditPayload::Kind::kUpdatePins;
    cmd.pin_block_id = session.block;
    cmd.old_rect = br;
    cmd.new_rect = br;
    cmd.old_pins = std::move(session.before_pins);
    cmd.new_pins = sorted;
    cmd.before_routes = std::move(session.before_routes);
    if (mode_ == RouteMode::kAsync && async_router_) {
      async_router_->Settle();
      std::vector<localroute::Id> updated;
      SafePollAsync(std::numeric_limits<std::size_t>::max(), &updated);
      UpdateRouteCacheForIds(updated);
    }
    const auto& settled_routes = ActiveView().all_routes();
    for (const auto& original : cmd.before_routes) {
      const auto now = settled_routes.find(original.first);
      if (now != settled_routes.end() &&
          now->second.status != localroute::Status::kPending) {
        cmd.after_routes.emplace_back(now->first, now->second);
      }
    }
    if (!std::equal(sorted.begin(), sorted.end(), current_pins.begin(),
                    SamePin)) {
      // Order changes for the label list, not the geometry of any pin.
      PreviewSubsystemPortPins(session.block, br, sorted);
      RestoreRoutesBatch(cmd.after_routes);
    }
    if (CanvasBlockState* bv = canvas_model_.FindBlock(session.block)) {
      auto& bv_delta = cmd.block_visual_delta.Ensure();
      bv_delta.before.port_labels = bv->port_labels;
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
          const std::string def = (is_in ? "In" : "Out") + std::to_string(ord);
          bv->port_labels.push_back({p.id, def, def, true});
        }
      }
      bv_delta.after.port_labels = bv->port_labels;
    }
    PushEditPayload(std::move(cmd), QStringLiteral("Move Subsystem Port"));
  }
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
            MarkProjectModified();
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
  update();
}

void CanvasWidget::ShowViewmarksMenu(const QPoint& global_pos) {
  RefreshViewmarksValidity();
  QMenu menu(this);
  QAction* open_gallery = menu.addAction("Open Viewmarks Gallery...");
  menu.addSeparator();
  QAction* add_personal = menu.addAction("Viewmark This View (Personal)");
  QAction* add_model = menu.addAction("Viewmark This View (Model)");
  menu.addSeparator();
  std::vector<Viewmark> personal_vms = PersonalViewmarks();
  std::vector<Viewmark> combined;
  combined.reserve(personal_vms.size() + scene_.pages.viewmarks.size());
  combined.insert(combined.end(), personal_vms.begin(), personal_vms.end());
  combined.insert(combined.end(), scene_.pages.viewmarks.begin(),
                  scene_.pages.viewmarks.end());
  std::vector<std::pair<QAction*, std::size_t>> jump_actions;
  for (std::size_t i = 0; i < combined.size(); ++i) {
    const Viewmark& vm = combined[i];
    QAction* a = menu.addAction(QString("%1  %2").arg(
        vm.is_model ? QStringLiteral("[Model]") : QStringLiteral("[Personal]"),
        QString::fromUtf8(vm.name.c_str())));
    a->setEnabled(!vm.dimmed);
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
        QLineEdit::Normal, QString("View %1").arg(combined.size() + 1), &ok);
    if (ok && !name.trimmed().isEmpty()) {
      AddCurrentViewmark(chosen == add_model, name);
    }
    return;
  }
  for (const auto& pair : jump_actions) {
    if (pair.first != chosen) continue;
    const Viewmark& mark = combined[pair.second];
    JumpToViewmarkById(QString::fromStdString(mark.id), mark.is_model);
    return;
  }
}

void CanvasWidget::OpenBusElementPicker(localroute::Id block_id,
                                        const QPoint& screen_pos) {
  if (GuardCanvasLocked()) return;
  if (!overlays_.bus_element_picker) return;
  const auto& view = ActiveView();
  if (!view.all_blocks().count(block_id)) return;
  QStringList candidates;
  auto add_candidate = [&candidates](const QString& name) {
    const QString trimmed = name.trimmed();
    if (!trimmed.isEmpty() && !candidates.contains(trimmed)) {
      candidates.append(trimmed);
    }
  };
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto cit = view.all_conns().find(cid);
    if (cit == view.all_conns().end() || cit->second.dst != block_id) continue;
    if (const CanvasSignalState* sig = canvas_model_.FindSignal(cid)) {
      for (const auto& leaf : sig->bus_leaf_values) {
        add_candidate(QString::fromUtf8(leaf.first.data(),
                                        static_cast<int>(leaf.first.size())));
      }
      if (!sig->name.empty()) {
        add_candidate(QString::fromUtf8(sig->name.data(),
                                        static_cast<int>(sig->name.size())));
      }
    }
    const auto src_conns = view.adjacent_conns(cit->second.src);
    for (localroute::Id scid : src_conns) {
      const auto scit = view.all_conns().find(scid);
      if (scit != view.all_conns().end() &&
          scit->second.dst == cit->second.src) {
        if (const CanvasSignalState* in_sig = canvas_model_.FindSignal(scid)) {
          if (!in_sig->name.empty()) {
            add_candidate(QString::fromUtf8(
                in_sig->name.data(), static_cast<int>(in_sig->name.size())));
          }
        }
      }
    }
  }
  if (const CanvasBlockState* vis = canvas_model_.FindBlock(block_id)) {
    for (const PortElementLabel& pl : vis->port_labels) {
      if (!pl.element_name.empty()) {
        add_candidate(QString::fromUtf8(
            pl.element_name.data(), static_cast<int>(pl.element_name.size())));
      }
    }
  }
  const QStringList fallback{QStringLiteral("sig1"), QStringLiteral("sig2"),
                             QStringLiteral("velocity"),
                             QStringLiteral("position"),
                             QStringLiteral("status")};
  for (const QString& fb : fallback) {
    add_candidate(fb);
  }
  overlays_.bus_element_picker->OpenForBlock(block_id, candidates, screen_pos,
                                             rect());
}

void CanvasWidget::AddBusSelectorOutputPin(localroute::Id block_id,
                                           const QString& signal_name) {
  if (GuardCanvasLocked()) return;
  const QString trimmed = signal_name.trimmed();
  if (trimmed.isEmpty()) return;
  const auto& view = ActiveView();
  const auto bit = view.all_blocks().find(block_id);
  if (bit == view.all_blocks().end()) return;

  const localroute::Block old_blk = bit->second;
  CanvasBlockState* vis = canvas_model_.FindBlock(block_id);
  CanvasBlockState old_vis;
  if (vis) old_vis = *vis;

  std::vector<localroute::Pin> other_pins;
  std::vector<localroute::Pin> right_pins;
  localroute::Id max_right_id = 199;
  for (const localroute::Pin& p : old_blk.pins) {
    if (p.dirs & localroute::kRight) {
      right_pins.push_back(p);
      max_right_id = std::max(max_right_id, p.id);
    } else {
      other_pins.push_back(p);
    }
  }
  const localroute::Id new_pin_id = max_right_id + 1;
  right_pins.push_back(
      localroute::Pin{new_pin_id, 1.0, 0.5, localroute::kRight});

  localroute::Rect new_rect = old_blk.rect;
  const double need_h =
      std::max(40.0, static_cast<double>(right_pins.size()) * 20.0 + 16.0);
  if (new_rect.b - new_rect.t < need_h) {
    const double cy = (new_rect.t + new_rect.b) * 0.5;
    new_rect.t = cy - need_h * 0.5;
    new_rect.b = cy + need_h * 0.5;
  }

  const int rcnt = static_cast<int>(right_pins.size());
  for (int i = 0; i < rcnt; ++i) {
    right_pins[static_cast<std::size_t>(i)].y =
        (static_cast<double>(i) + 0.5) / static_cast<double>(rcnt);
  }
  std::vector<localroute::Pin> new_pins = std::move(other_pins);
  new_pins.insert(new_pins.end(), right_pins.begin(), right_pins.end());

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kUpdatePins;
  cmd.pin_block_id = block_id;
  cmd.old_rect = old_blk.rect;
  cmd.new_rect = new_rect;
  cmd.old_pins = old_blk.pins;
  cmd.new_pins = new_pins;
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    if (const auto rit = view.all_routes().find(cid);
        rit != view.all_routes().end()) {
      cmd.before_routes.emplace_back(cid, rit->second);
    }
  }

  if (mode_ == RouteMode::kSync && sync_router_) {
    (void)sync_router_->UpdateBlockPins(block_id, new_rect,
                                        std::move(new_pins));
    const auto changed = sync_router_->RerouteAffected({block_id});
    UpdateRouteCacheForIds(changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    const auto surviving =
        async_router_->UpdateBlockPins(block_id, new_rect, std::move(new_pins));
    UpdateRouteCacheForIds(surviving);
  }

  if (vis) {
    const QByteArray utf8 = trimmed.toUtf8();
    PortElementLabel lbl;
    lbl.pin_id = new_pin_id;
    lbl.element_name =
        std::string(utf8.constData(), static_cast<std::size_t>(utf8.size()));
    lbl.expanded = true;
    vis->port_labels.push_back(std::move(lbl));
    if (vis->main_parameter.empty()) {
      vis->main_parameter = trimmed.toStdString();
    } else {
      vis->main_parameter += "," + trimmed.toStdString();
    }
    auto& bv_delta = cmd.block_visual_delta.Ensure();
    bv_delta.before = std::move(old_vis);
    bv_delta.after = *vis;
  }

  for (const auto& route : cmd.before_routes) {
    if (const auto cur = ActiveView().all_routes().find(route.first);
        cur != ActiveView().all_routes().end() &&
        cur->second.status != localroute::Status::kPending &&
        cur->second.points.size() >= 2) {
      cmd.after_routes.emplace_back(route.first, cur->second);
    }
  }
  PushEditPayload(std::move(cmd), QStringLiteral("Add Bus Output Element"));
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

localroute::Id CanvasWidget::CreatePairedFromForGoto(
    localroute::Id source_block_id, QPointF world_center) {
  if (GuardCanvasLocked()) return 0;
  const CanvasBlockState* src = canvas_model_.FindBlock(source_block_id);
  if (!src ||
      (src->shape != BlockShape::kGoto && src->shape != BlockShape::kFrom)) {
    return 0;
  }
  const bool make_from = (src->shape == BlockShape::kGoto);
  BlockTemplate paired;
  paired.name = make_from ? QStringLiteral("From") : QStringLiteral("Goto");
  paired.block_name = paired.name;
  paired.type_id = make_from ? QStringLiteral("builtin.routing.from")
                             : QStringLiteral("builtin.routing.goto");
  paired.width = 76.0;
  paired.height = 28.0;
  paired.left_pins = make_from ? 0 : 1;
  paired.right_pins = make_from ? 1 : 0;
  paired.shape = make_from ? BlockShape::kFrom : BlockShape::kGoto;
  paired.kind = make_from ? BlockKind::kFrom : BlockKind::kGoto;
  const std::string tag =
      !src->tag.empty() ? src->tag
                        : (src->main_parameter.empty() ? std::string("A")
                                                       : src->main_parameter);
  paired.main_parameter =
      QString::fromUtf8(tag.data(), static_cast<int>(tag.size()));
  return AddBlockFromTemplate(paired, world_center);
}
