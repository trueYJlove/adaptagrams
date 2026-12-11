// Viewmarks, inspector visual sync, port value refresh, and hierarchy ops.
// Captures viewport thumbnails and propagates inspector edits to the model.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QApplication>
#include <QBuffer>
#include <QClipboard>
#include <QDateTime>
#include <QDebug>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QScreen>
#include <QtGlobal>
#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <utility>

#include "canvas_geometry.h"
#include "canvas_widget.h"
#include "interaction_config.h"

using namespace canvas_geometry;

QPixmap CanvasWidget::CaptureViewportThumbnail(QSize size) {
  QPixmap pm(size);
  pm.fill(Qt::white);
  if (width() <= 0 || height() <= 0) return pm;
  QPixmap full(this->size());
  full.fill(Qt::white);
  render(&full);
  return full.scaled(size, Qt::KeepAspectRatio, Qt::SmoothTransformation);
}

void CanvasWidget::RefreshViewmarksValidity() {
  auto page_still_exists = [this](const Viewmark& vm) -> bool {
    if (vm.page_id == 0 || vm.page_id == current_page_id_) return true;
    if (ActiveView().all_blocks().count(vm.page_id) != 0) return true;
    for (const auto& sp : saved_pages_) {
      if (sp.first == current_page_id_ || sp.first == vm.page_id) continue;
      if (sp.second && sp.second->router &&
          sp.second->router->all_blocks().count(vm.page_id) != 0) {
        return true;
      }
    }
    return false;
  };
  for (Viewmark& vm : viewmarks_) {
    vm.dimmed = !page_still_exists(vm);
  }
  if (viewmarks_gallery_ && viewmarks_gallery_->isVisible()) {
    viewmarks_gallery_->Populate({}, viewmarks_);
  }
}

void CanvasWidget::AddCurrentViewmark(bool is_model, const QString& name) {
  Viewmark vm;
  vm.id = QString("vm_%1_%2")
              .arg(is_model ? "m" : "p")
              .arg(QDateTime::currentMSecsSinceEpoch())
              .toStdString();
  vm.name = name.toStdString();
  vm.is_model = is_model;
  vm.page_id = current_page_id_;
  vm.navigation_stack = navigation_stack_;
  vm.zoom = zoom_;
  vm.pan_x = pan_offset_.x();
  vm.pan_y = pan_offset_.y();
  vm.dimmed = false;

  const QPixmap thumb = CaptureViewportThumbnail(QSize(140, 90));
  QByteArray png_bytes;
  QBuffer buf(&png_bytes);
  if (buf.open(QIODevice::WriteOnly)) {
    thumb.save(&buf, "PNG");
    vm.thumbnail_png_base64 = png_bytes.toBase64().toStdString();
  }

  if (is_model) {
    viewmarks_.push_back(std::move(vm));
  } else {
    auto settings = canvas::core::ConfigService::CreateSettings();
    const int n =
        settings->beginReadArray(QStringLiteral("personal_viewmarks"));
    std::vector<Viewmark> personal;
    for (int i = 0; i < n; ++i) {
      settings->setArrayIndex(i);
      Viewmark pv;
      pv.id = settings->value(QStringLiteral("id")).toString().toStdString();
      pv.name =
          settings->value(QStringLiteral("name")).toString().toStdString();
      pv.is_model = false;
      pv.page_id = static_cast<localroute::Id>(
          settings->value(QStringLiteral("page_id")).toULongLong());
      for (const QVariant& v :
           settings->value(QStringLiteral("stack")).toList()) {
        pv.navigation_stack.push_back(
            static_cast<localroute::Id>(v.toULongLong()));
      }
      pv.zoom = settings->value(QStringLiteral("zoom"), 1.0).toDouble();
      pv.pan_x = settings->value(QStringLiteral("pan_x"), 0.0).toDouble();
      pv.pan_y = settings->value(QStringLiteral("pan_y"), 0.0).toDouble();
      pv.thumbnail_png_base64 =
          settings->value(QStringLiteral("thumb")).toString().toStdString();
      if (!pv.name.empty()) personal.push_back(std::move(pv));
    }
    settings->endArray();
    personal.push_back(std::move(vm));
    settings->beginWriteArray(QStringLiteral("personal_viewmarks"),
                              static_cast<int>(personal.size()));
    for (int i = 0; i < static_cast<int>(personal.size()); ++i) {
      const Viewmark& item = personal[static_cast<std::size_t>(i)];
      settings->setArrayIndex(i);
      settings->setValue(QStringLiteral("id"), QString::fromStdString(item.id));
      settings->setValue(QStringLiteral("name"),
                         QString::fromStdString(item.name));
      settings->setValue(QStringLiteral("page_id"),
                         static_cast<qulonglong>(item.page_id));
      QVariantList st;
      for (localroute::Id pid : item.navigation_stack) {
        st.append(static_cast<qulonglong>(pid));
      }
      settings->setValue(QStringLiteral("stack"), st);
      settings->setValue(QStringLiteral("zoom"), item.zoom);
      settings->setValue(QStringLiteral("pan_x"), item.pan_x);
      settings->setValue(QStringLiteral("pan_y"), item.pan_y);
      settings->setValue(QStringLiteral("thumb"),
                         QString::fromStdString(item.thumbnail_png_base64));
    }
    settings->endArray();
  }
}

bool CanvasWidget::JumpToViewmarkById(const QString& id, bool is_model) {
  RefreshViewmarksValidity();
  const std::string sid = id.toStdString();
  if (is_model) {
    for (const Viewmark& vm : viewmarks_) {
      if (vm.id == sid) {
        if (vm.dimmed) return false;
        if (vm.page_id != current_page_id_) {
          if (vm.page_id == 0) {
            NavigateToPageIndex(0);
          } else if (saved_pages_.count(vm.page_id)) {
            SaveCurrentPage();
            navigation_stack_ = vm.navigation_stack;
            current_page_id_ = vm.page_id;
            ActivatePage(*saved_pages_[vm.page_id]);
            emit BreadcrumbChanged(BuildBreadcrumb());
          }
        }
        zoom_ = std::clamp(vm.zoom, interaction_config_.minimum_zoom,
                           interaction_config_.maximum_zoom);
        pan_offset_ = QPointF(vm.pan_x, vm.pan_y);
        UpdateViewportPriority();
        SyncActionBarOverlay();
        update();
        emit StatusChanged();
        return true;
      }
    }
  }
  return false;
}

ViewmarksGalleryWidget* CanvasWidget::OpenViewmarksGallery() {
  RefreshViewmarksValidity();
  if (!viewmarks_gallery_) {
    viewmarks_gallery_ = new ViewmarksGalleryWidget(this);
    connect(viewmarks_gallery_, &ViewmarksGalleryWidget::AddViewmarkRequested,
            this, [this](bool is_model, const QString& name) {
              AddCurrentViewmark(is_model, name);
              OpenViewmarksGallery();
            });
    connect(viewmarks_gallery_, &ViewmarksGalleryWidget::JumpViewmarkRequested,
            this, [this](const QString& id, bool is_model) {
              (void)JumpToViewmarkById(id, is_model);
            });
    connect(
        viewmarks_gallery_, &ViewmarksGalleryWidget::DeleteViewmarkRequested,
        this, [this](const QString& id, bool is_model) {
          if (!is_model) return;
          const std::string sid = id.toStdString();
          viewmarks_.erase(
              std::remove_if(viewmarks_.begin(), viewmarks_.end(),
                             [&](const Viewmark& vm) { return vm.id == sid; }),
              viewmarks_.end());
          OpenViewmarksGallery();
        });
    connect(viewmarks_gallery_,
            &ViewmarksGalleryWidget::RenameViewmarkRequested, this,
            [this](const QString& id, bool is_model, const QString& new_name) {
              if (!is_model) return;
              const std::string sid = id.toStdString();
              for (Viewmark& vm : viewmarks_) {
                if (vm.id == sid) {
                  vm.name = new_name.toStdString();
                  break;
                }
              }
              OpenViewmarksGallery();
            });
    connect(viewmarks_gallery_,
            &ViewmarksGalleryWidget::RefreshViewmarkRequested, this,
            [this](const QString& id, bool is_model) {
              if (!is_model) return;
              const std::string sid = id.toStdString();
              const QPixmap thumb = CaptureViewportThumbnail(QSize(140, 90));
              QByteArray png_bytes;
              QBuffer buf(&png_bytes);
              if (buf.open(QIODevice::WriteOnly)) {
                thumb.save(&buf, "PNG");
              }
              for (Viewmark& vm : viewmarks_) {
                if (vm.id == sid) {
                  vm.zoom = zoom_;
                  vm.pan_x = pan_offset_.x();
                  vm.pan_y = pan_offset_.y();
                  vm.thumbnail_png_base64 = png_bytes.toBase64().toStdString();
                  break;
                }
              }
              OpenViewmarksGallery();
            });
  }

  std::vector<Viewmark> personal_vms;
  {
    auto settings = canvas::core::ConfigService::CreateSettings();
    const int n =
        settings->beginReadArray(QStringLiteral("personal_viewmarks"));
    for (int i = 0; i < n; ++i) {
      settings->setArrayIndex(i);
      Viewmark pv;
      pv.id = settings->value(QStringLiteral("id")).toString().toStdString();
      pv.name =
          settings->value(QStringLiteral("name")).toString().toStdString();
      pv.is_model = false;
      pv.page_id = static_cast<localroute::Id>(
          settings->value(QStringLiteral("page_id")).toULongLong());
      for (const QVariant& v :
           settings->value(QStringLiteral("stack")).toList()) {
        pv.navigation_stack.push_back(
            static_cast<localroute::Id>(v.toULongLong()));
      }
      pv.zoom = settings->value(QStringLiteral("zoom"), 1.0).toDouble();
      pv.pan_x = settings->value(QStringLiteral("pan_x"), 0.0).toDouble();
      pv.pan_y = settings->value(QStringLiteral("pan_y"), 0.0).toDouble();
      pv.thumbnail_png_base64 =
          settings->value(QStringLiteral("thumb")).toString().toStdString();
      if (!pv.name.empty()) personal_vms.push_back(std::move(pv));
    }
    settings->endArray();
  }
  viewmarks_gallery_->Populate(personal_vms, viewmarks_);
  viewmarks_gallery_->show();
  viewmarks_gallery_->raise();
  return viewmarks_gallery_;
}

bool CanvasWidget::GetSingleSelectedBlockId(localroute::Id* out_id) const {
  if (selected_blocks_.size() != 1 || !highlighted_conns_.empty() ||
      !selected_dangling_ids_.empty() || !selected_annotations_.empty() ||
      !selected_area_ids_.empty() || selected_area_id_ != 0) {
    return false;
  }
  const localroute::Id bid = *selected_blocks_.begin();
  if (!ActiveView().all_blocks().count(bid)) return false;
  if (out_id) *out_id = bid;
  return true;
}

bool CanvasWidget::GetSingleSelectedConnId(localroute::Id* out_id) const {
  if (highlighted_conns_.size() != 1 || !selected_blocks_.empty() ||
      !selected_dangling_ids_.empty() || !selected_annotations_.empty() ||
      !selected_area_ids_.empty() || selected_area_id_ != 0) {
    return false;
  }
  const localroute::Id cid = *highlighted_conns_.begin();
  if (!ActiveView().all_conns().count(cid)) return false;
  if (out_id) *out_id = cid;
  return true;
}

void CanvasWidget::UpdateBlockVisualFromInspector(
    localroute::Id block_id, const CanvasBlockState& updated) {
  if (GuardCanvasLocked()) return;
  if (!ActiveView().all_blocks().count(block_id)) return;
  CanvasBlockState& cur = canvas_model_.EnsureBlock(block_id, updated.name);
  cur = updated;
  content_preview_cache_.erase(block_id);
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  emit SelectionChanged();
  emit HierarchyChanged();
}

void CanvasWidget::UpdateSignalVisualFromInspector(
    localroute::Id conn_id, const CanvasSignalState& updated) {
  if (GuardCanvasLocked()) return;
  if (!ActiveView().all_conns().count(conn_id)) return;
  CanvasSignalState& cur = canvas_model_.EnsureSignal(conn_id);
  cur = updated;
  SyncRouterEquipotentialNets();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  emit SelectionChanged();
  emit HierarchyChanged();
}

void CanvasWidget::RequestPortValueRefresh() {
  port_value_refresh_pending_ = true;
  if (!port_value_refresh_timer_.isActive()) {
    port_value_refresh_timer_.start(
        std::max(50, interaction_config_.port_value_refresh_interval_ms));
  }
}

void CanvasWidget::SetSignalPortValue(localroute::Id conn_id,
                                      PortValueState state,
                                      const std::string& value_text) {
  if (!ActiveView().all_conns().count(conn_id)) return;
  CanvasSignalState& sig = canvas_model_.EnsureSignal(conn_id);
  sig.value_state = state;
  sig.value_text = value_text;
  sig.simulation_preview_state = simulation_visual_preview_enabled_;
  RequestPortValueRefresh();
}

void CanvasWidget::SetSampleTimePreset(const std::string& preset_name) {
  theme_config_.sample_time_preset =
      preset_name.empty() ? std::string("classic") : preset_name;
  theme_config_.sample_time_palette =
      canvas::core::SampleTimePalette::ForPreset(
          theme_config_.sample_time_preset);
  if (config_service_) {
    config_service_->SetTheme(theme_config_);
  }
  if (timing_legend_dialog_ && timing_legend_dialog_->isVisible()) {
    OpenTimingLegendDialog();
  }
  update();
}

void CanvasWidget::SetSampleTimeFilter(
    const std::unordered_set<std::string>& enabled_rates) {
  sample_time_filter_ = enabled_rates;
  update();
}

bool CanvasWidget::FocusBlocksBySampleTime(const QString& rate_code) {
  const std::string target = rate_code.toStdString();
  if (target.empty()) return false;
  const auto& view = ActiveView();
  std::vector<localroute::Id> matched;
  localroute::Rect first_rect{};
  bool have_first = false;
  for (const auto& bkv : view.all_blocks()) {
    const CanvasBlockState* vis = canvas_model_.FindBlock(bkv.first);
    if (vis && vis->sample_time == target) {
      matched.push_back(bkv.first);
      if (!have_first || bkv.first < matched.front()) {
        first_rect = bkv.second.rect;
        have_first = true;
      }
    }
  }
  if (matched.empty()) return false;
  ClearAllSelectionSets();
  for (localroute::Id id : matched) {
    selected_blocks_.insert(id);
  }
  SetReferenceBlock(matched.front());
  if (have_first) {
    PanViewportCenterTo(QPointF((first_rect.l + first_rect.r) * 0.5,
                                (first_rect.t + first_rect.b) * 0.5));
  }
  SyncActionBarOverlay();
  update();
  emit SelectionChanged();
  return true;
}

TimingLegendDialog* CanvasWidget::OpenTimingLegendDialog() {
  if (!timing_legend_dialog_) {
    timing_legend_dialog_ = new TimingLegendDialog(this);
    connect(timing_legend_dialog_, &TimingLegendDialog::PresetChanged, this,
            [this](const QString& preset) {
              SetSampleTimePreset(preset.toStdString());
            });
    connect(timing_legend_dialog_, &TimingLegendDialog::RateFilterChanged, this,
            [this](const QStringList& enabled) {
              std::unordered_set<std::string> set;
              for (const QString& r : enabled) {
                set.insert(r.toStdString());
              }
              SetSampleTimeFilter(set);
            });
    connect(timing_legend_dialog_,
            &TimingLegendDialog::RateSourceFocusRequested, this,
            [this](const QString& rate_code) {
              (void)FocusBlocksBySampleTime(rate_code);
            });
  }

  std::unordered_map<std::string, int> counts;
  auto accum_model = [&](const CanvasModel& m) {
    for (const auto& bkv : m.blocks()) {
      if (!bkv.second.sample_time.empty()) {
        ++counts[bkv.second.sample_time];
      }
    }
    for (const auto& skv : m.signal_states()) {
      if (!skv.second.sample_time.empty()) {
        ++counts[skv.second.sample_time];
      }
    }
  };
  accum_model(canvas_model_);
  for (const auto& sp : saved_pages_) {
    if (sp.first != current_page_id_ && sp.second) {
      accum_model(sp.second->model);
    }
  }

  struct SlotMeta {
    const char* code;
    const char* desc;
    double period;
  };
  static const std::array<SlotMeta, 13> kCanonicalSlots{{
      {"Cont", "Continuous", 0.0},
      {"FiM", "Fixed in Minor Step", 0.0},
      {"D1", "Discrete 1", 0.01},
      {"D2", "Discrete 2", 0.02},
      {"D3", "Discrete 3", 0.05},
      {"D4", "Discrete 4", 0.1},
      {"D5", "Discrete 5", 0.2},
      {"A1", "Asynchronous", 0.0},
      {"IE", "Init / Term / Reset", 0.0},
      {"Inf", "Constant (Inf)", 0.0},
      {"M1", "Multirate", 0.0},
      {"U1", "Union Rate", 0.0},
      {"Trig", "Triggered", 0.0},
  }};

  std::vector<TimingLegendDialog::RateEntry> entries;
  std::unordered_set<std::string> seen;
  auto push_slot = [&](const std::string& code, const QString& desc,
                       double period) {
    if (!seen.insert(code).second) return;
    TimingLegendDialog::RateEntry e;
    e.code = QString::fromStdString(code);
    e.description = desc;
    e.period_sec = period;
    e.color =
        QColor::fromRgba(static_cast<QRgb>(canvas::core::ResolveSampleTimeColor(
            code, theme_config_.sample_time_palette)));
    e.block_count = counts.count(code) ? counts[code] : 0;
    e.checked = sample_time_filter_.empty() || sample_time_filter_.count(code);
    entries.push_back(std::move(e));
  };

  for (const SlotMeta& s : kCanonicalSlots) {
    push_slot(s.code, QString::fromUtf8(s.desc), s.period);
  }
  for (const auto& ck : counts) {
    push_slot(ck.first, QStringLiteral("Custom Rate"), 0.0);
  }
  timing_legend_dialog_->Populate(entries, theme_config_.sample_time_preset);
  timing_legend_dialog_->show();
  timing_legend_dialog_->raise();
  return timing_legend_dialog_;
}

void CanvasWidget::SetSelectedBlockPorts(int left, int right, int top,
                                         int bottom) {
  if (selected_blocks_.size() != 1) return;
  SetBlockPorts(*selected_blocks_.begin(), left, right, top, bottom);
}

void CanvasWidget::ResetBlockPorts(localroute::Id block_id) {
  int l = 0, r = 0, t = 0, b = 0;
  if (!ActiveView().all_blocks().count(block_id)) return;
  const auto& pins = ActiveView().block(block_id).pins;
  for (const auto& p : pins) {
    if (IsInputPinSide(ClassifyPinSide(p)))
      ++l;
    else
      ++r;
  }
  (void)t;
  (void)b;
  SetBlockPorts(block_id, l, r, 0, 0);
}

void CanvasWidget::SetBlockPorts(localroute::Id block_id, int left, int right,
                                 int top, int bottom) {
  if (GuardCanvasLocked()) return;
  const auto& view = ActiveView();
  if (!view.all_blocks().count(block_id)) return;
  const localroute::Block old_blk = view.block(block_id);
  const CanvasBlockState* old_vis = canvas_model_.FindBlock(block_id);
  std::vector<localroute::Pin> new_pins =
      BuildPinsForCounts(left, right, top, bottom);

  localroute::Rect new_rect = old_blk.rect;
  const bool is_narrow = old_vis && old_vis->shape == BlockShape::kNarrowBar;
  const double need_h = std::max(40.0, std::max(left, right) * 20.0 + 16.0);
  const double need_w =
      is_narrow ? theme_config_.mux_bar_world_width_px
                : std::max(60.0, std::max(top, bottom) * 24.0 + 20.0);
  const double cx = (new_rect.l + new_rect.r) * 0.5;
  const double cy = (new_rect.t + new_rect.b) * 0.5;
  if (!is_narrow && (new_rect.r - new_rect.l < need_w)) {
    new_rect.l = cx - need_w * 0.5;
    new_rect.r = cx + need_w * 0.5;
  }
  if (new_rect.b - new_rect.t < need_h) {
    new_rect.t = cy - need_h * 0.5;
    new_rect.b = cy + need_h * 0.5;
  }

  std::unordered_set<localroute::Id> new_pin_ids;
  for (const auto& p : new_pins) new_pin_ids.insert(p.id);

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kUpdatePins;
  cmd.pin_block_id = block_id;
  cmd.old_rect = old_blk.rect;
  cmd.new_rect = new_rect;
  cmd.old_pins = old_blk.pins;
  cmd.new_pins = new_pins;

  std::vector<localroute::Id> removed_cids;
  const auto& all_conns = view.all_conns();
  const auto& all_routes = view.all_routes();
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto cit = all_conns.find(cid);
    if (cit == all_conns.end()) continue;
    const localroute::Conn& c = cit->second;
    if (const auto rit = all_routes.find(cid); rit != all_routes.end()) {
      cmd.before_routes.emplace_back(cid, rit->second);
    }
    if ((c.src == block_id && !new_pin_ids.count(c.sp)) ||
        (c.dst == block_id && !new_pin_ids.count(c.dp))) {
      cmd.conns.push_back(c);
      if (const CanvasSignalState* visual = canvas_model_.FindSignal(cid)) {
        cmd.signal_visuals.emplace_back(cid, *visual);
      }
      removed_cids.push_back(cid);
    }
  }

  QElapsedTimer timer;
  timer.start();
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
  for (localroute::Id cid : removed_cids) {
    highlighted_conns_.erase(cid);
    RemoveRouteCacheEntry(cid);
    canvas_model_.RemoveSignal(cid);
  }
  for (const auto& route : cmd.before_routes) {
    const auto current = ActiveView().all_routes().find(route.first);
    if (current != ActiveView().all_routes().end()) {
      cmd.after_routes.emplace_back(route.first, current->second);
    }
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  PushEditPayload(std::move(cmd), QStringLiteral("Update Block Ports"));
  RefreshAfterIncrementalEdit();
}

localroute::Id CanvasWidget::AddWire(localroute::Id src_block,
                                     localroute::Id src_pin,
                                     localroute::Id dst_block,
                                     localroute::Id dst_pin,
                                     const CanvasSignalState* initial_signal) {
  if (GuardCanvasLocked()) return 0;
  if (IsBusbarBlock(src_block) && IsBusbarBlock(dst_block)) return 0;
  const localroute::Id new_cid = next_conn_id_++;
  const localroute::Conn conn{new_cid, src_block, src_pin, dst_block, dst_pin};
  selected_blocks_.clear();
  highlighted_conns_.clear();
  selected_dangling_ids_.clear();
  selected_annotations_.clear();
  selected_area_ids_.clear();
  selected_area_id_ = 0;
  has_last_signal_click_ = false;
  last_signal_click_conn_id_ = 0;
  highlighted_conns_.insert(new_cid);

  if (initial_signal != nullptr) {
    canvas_model_.EnsureSignal(new_cid) = *initial_signal;
  } else {
    const PhysicalDomain da = EffectivePinDomain(src_block, src_pin);
    const PhysicalDomain db = EffectivePinDomain(dst_block, dst_pin);
    if (da != PhysicalDomain::kNone && da == db) {
      CanvasSignalState& sig = canvas_model_.EnsureSignal(new_cid);
      sig.type = SignalType::kPhysical;
      sig.domain = da;
    }
  }

  QElapsedTimer timer;
  timer.start();
  AddConnectorIncremental(conn);
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kAddItems;
  cmd.conns.push_back(conn);
  if (const CanvasSignalState* visual = canvas_model_.FindSignal(new_cid)) {
    cmd.signal_visuals.emplace_back(new_cid, *visual);
  }
  if (const auto rit = ActiveView().all_routes().find(new_cid);
      rit != ActiveView().all_routes().end()) {
    cmd.after_routes.emplace_back(new_cid, rit->second);
  }
  PushEditPayload(std::move(cmd), QStringLiteral("Connect Wire"));
  RefreshAfterIncrementalEdit();
  return new_cid;
}

void CanvasWidget::UpdateDiagram() {
  const auto& view = ActiveView();
  const auto& all_conns = view.all_conns();
  if (all_conns.empty()) {
    update();
    return;
  }

  std::unordered_map<localroute::Id, SignalType> derived_type;
  std::unordered_map<localroute::Id, PhysicalDomain> derived_domain;
  std::unordered_map<localroute::Id, int> derived_dim;
  std::unordered_map<localroute::Id, std::vector<localroute::Id>>
      incoming_conns;
  derived_type.reserve(all_conns.size());
  derived_domain.reserve(all_conns.size());
  derived_dim.reserve(all_conns.size());

  auto is_goto = [](const CanvasBlockState* vis) {
    return vis &&
           (vis->kind == BlockKind::kGoto || vis->shape == BlockShape::kGoto);
  };
  auto is_from = [](const CanvasBlockState* vis) {
    return vis &&
           (vis->kind == BlockKind::kFrom || vis->shape == BlockShape::kFrom);
  };
  auto is_auto_derived_type = [](SignalType t) {
    return t == SignalType::kScalar || t == SignalType::kVirtualBus ||
           t == SignalType::kPhysical;
  };

  for (const auto& kv : all_conns) {
    const localroute::Conn& c = kv.second;
    incoming_conns[c.dst].push_back(kv.first);
    const CanvasSignalState* existing = canvas_model_.FindSignal(kv.first);
    const SignalType prev_type =
        existing ? existing->type : SignalType::kScalar;
    const PhysicalDomain prev_domain =
        existing ? existing->domain : PhysicalDomain::kNone;
    derived_dim[kv.first] =
        existing ? std::max(1, existing->signal_dimension) : 1;
    const PhysicalDomain da = EffectivePinDomain(c.src, c.sp);
    const PhysicalDomain db = EffectivePinDomain(c.dst, c.dp);
    if (da != PhysicalDomain::kNone && da == db) {
      derived_type[kv.first] = SignalType::kPhysical;
      derived_domain[kv.first] = da;
      continue;
    }
    const CanvasBlockState* src_vis = canvas_model_.FindBlock(c.src);
    if (src_vis && src_vis->kind == BlockKind::kBusCreator) {
      derived_type[kv.first] = SignalType::kVirtualBus;
      derived_domain[kv.first] = PhysicalDomain::kNone;
    } else if (is_auto_derived_type(prev_type)) {
      derived_type[kv.first] = SignalType::kScalar;
      derived_domain[kv.first] = PhysicalDomain::kNone;
    } else {
      // Preserve explicit manual/preset non-scalar types such as kWide,
      // kControl, kVariableSize, kNonvirtualBus, and kArrayBus.
      derived_type[kv.first] = prev_type;
      derived_domain[kv.first] = prev_domain;
    }
  }

  constexpr int kMaxSignalDimension = 65536;

  // Propagate virtual bus types and signal dimensions across Bus Creators and
  // paired Goto -> From tags with SCC cycle isolation (feedback edges
  // contribute constant 1 rather than re-accumulating unbounded dimensions).
  auto block_tag = [](const CanvasBlockState* vis) -> std::string {
    if (!vis) return {};
    return !vis->tag.empty() ? vis->tag : vis->main_parameter;
  };

  std::unordered_map<localroute::Id, std::size_t> conn_idx;
  conn_idx.reserve(all_conns.size());
  for (const auto& kv : all_conns) {
    const std::size_t idx = conn_idx.size();
    conn_idx.emplace(kv.first, idx);
  }
  std::unordered_map<localroute::Id, std::size_t> block_node;
  std::size_t next_node = conn_idx.size();
  auto ensure_block_node = [&](localroute::Id bid) -> std::size_t {
    const auto it = block_node.find(bid);
    if (it != block_node.end()) return it->second;
    const std::size_t idx = next_node++;
    block_node.emplace(bid, idx);
    return idx;
  };
  std::unordered_map<std::string, std::size_t> tag_node;
  auto ensure_tag_node = [&](const std::string& tag) -> std::size_t {
    const auto it = tag_node.find(tag);
    if (it != tag_node.end()) return it->second;
    const std::size_t idx = next_node++;
    tag_node.emplace(tag, idx);
    return idx;
  };
  for (const auto& kv : all_conns) {
    (void)ensure_block_node(kv.second.src);
    (void)ensure_block_node(kv.second.dst);
    const CanvasBlockState* dst_vis = canvas_model_.FindBlock(kv.second.dst);
    if (is_goto(dst_vis)) {
      const std::string t = block_tag(dst_vis);
      if (!t.empty()) (void)ensure_tag_node(t);
    }
    const CanvasBlockState* src_vis = canvas_model_.FindBlock(kv.second.src);
    if (is_from(src_vis)) {
      const std::string t = block_tag(src_vis);
      if (!t.empty()) (void)ensure_tag_node(t);
    }
  }
  std::vector<std::vector<std::size_t>> dep_adj(next_node);
  for (const auto& kv : all_conns) {
    const std::size_t ci = conn_idx[kv.first];
    dep_adj[ensure_block_node(kv.second.src)].push_back(ci);
    dep_adj[ci].push_back(ensure_block_node(kv.second.dst));
    const CanvasBlockState* dst_vis = canvas_model_.FindBlock(kv.second.dst);
    if (is_goto(dst_vis)) {
      const std::string t = block_tag(dst_vis);
      if (!t.empty()) dep_adj[ci].push_back(ensure_tag_node(t));
    }
    const CanvasBlockState* src_vis = canvas_model_.FindBlock(kv.second.src);
    if (is_from(src_vis)) {
      const std::string t = block_tag(src_vis);
      if (!t.empty()) dep_adj[ensure_tag_node(t)].push_back(ci);
    }
  }

  std::vector<int> scc_id(next_node, -1);
  {
    std::vector<int> dfn(next_node, -1);
    std::vector<int> low(next_node, -1);
    std::vector<bool> on_stack(next_node, false);
    std::vector<std::size_t> tarjan_stack;
    struct Frame {
      std::size_t u = 0;
      std::size_t ei = 0;
    };
    std::vector<Frame> dfs;
    int timer = 0;
    int next_scc = 0;
    for (std::size_t start = 0; start < next_node; ++start) {
      if (dfn[start] != -1) continue;
      dfn[start] = low[start] = timer++;
      on_stack[start] = true;
      tarjan_stack.push_back(start);
      dfs.push_back({start, 0});
      while (!dfs.empty()) {
        Frame& fr = dfs.back();
        const std::size_t u = fr.u;
        if (fr.ei < dep_adj[u].size()) {
          const std::size_t v = dep_adj[u][fr.ei++];
          if (dfn[v] == -1) {
            dfn[v] = low[v] = timer++;
            on_stack[v] = true;
            tarjan_stack.push_back(v);
            dfs.push_back({v, 0});
          } else if (on_stack[v]) {
            low[u] = std::min(low[u], dfn[v]);
          }
        } else {
          if (low[u] == dfn[u]) {
            while (!tarjan_stack.empty()) {
              const std::size_t w = tarjan_stack.back();
              tarjan_stack.pop_back();
              on_stack[w] = false;
              scc_id[w] = next_scc;
              if (w == u) break;
            }
            ++next_scc;
          }
          dfs.pop_back();
          if (!dfs.empty()) {
            const std::size_t p = dfs.back().u;
            low[p] = std::min(low[p], low[u]);
          }
        }
      }
    }
  }

  const std::size_t max_passes =
      std::min<std::size_t>(all_conns.size() + 1, 64);
  for (std::size_t pass = 0; pass < max_passes; ++pass) {
    bool changed = false;
    for (const auto& kv : all_conns) {
      const CanvasBlockState* src_vis = canvas_model_.FindBlock(kv.second.src);
      if (!src_vis || src_vis->kind != BlockKind::kBusCreator) continue;
      const auto in_it = incoming_conns.find(kv.second.src);
      if (in_it == incoming_conns.end() || in_it->second.empty()) continue;
      const int bc_scc = scc_id[block_node[kv.second.src]];
      long long sum_dim = 0;
      for (localroute::Id in_cid : in_it->second) {
        const int in_scc = scc_id[conn_idx[in_cid]];
        const int term = (in_scc == bc_scc) ? 1
                                            : std::clamp(derived_dim[in_cid], 1,
                                                         kMaxSignalDimension);
        sum_dim = std::min<long long>(kMaxSignalDimension, sum_dim + term);
      }
      const int target_dim = static_cast<int>(std::clamp<long long>(
          std::max<long long>(sum_dim,
                              static_cast<long long>(in_it->second.size())),
          1, kMaxSignalDimension));
      if (derived_dim[kv.first] != target_dim) {
        derived_dim[kv.first] = target_dim;
        changed = true;
      }
    }

    std::unordered_set<std::string> bus_tags;
    std::unordered_map<std::string, int> tag_dim;
    for (const auto& kv : all_conns) {
      const CanvasBlockState* dst_vis = canvas_model_.FindBlock(kv.second.dst);
      if (!is_goto(dst_vis)) continue;
      const std::string tag = block_tag(dst_vis);
      if (tag.empty()) continue;
      if (derived_type[kv.first] == SignalType::kVirtualBus) {
        bus_tags.insert(tag);
      }
      const int d = std::clamp(derived_dim[kv.first], 1, kMaxSignalDimension);
      auto it = tag_dim.find(tag);
      if (it == tag_dim.end() || d > it->second) {
        tag_dim[tag] = d;
      }
    }
    if (!bus_tags.empty() || !tag_dim.empty()) {
      for (const auto& kv : all_conns) {
        const CanvasBlockState* src_vis =
            canvas_model_.FindBlock(kv.second.src);
        if (!is_from(src_vis)) continue;
        const std::string tag = block_tag(src_vis);
        if (tag.empty()) continue;
        if (derived_type[kv.first] == SignalType::kScalar &&
            bus_tags.count(tag) != 0) {
          derived_type[kv.first] = SignalType::kVirtualBus;
          changed = true;
        }
        const auto td_it = tag_dim.find(tag);
        if (td_it != tag_dim.end() && derived_dim[kv.first] != td_it->second) {
          derived_dim[kv.first] = td_it->second;
          changed = true;
        }
      }
    }
    if (!changed) break;
  }

  for (const auto& kv : all_conns) {
    CanvasSignalState& sig = canvas_model_.EnsureSignal(kv.first);
    sig.type = derived_type[kv.first];
    sig.domain = derived_domain[kv.first];
    sig.signal_dimension =
        std::clamp(derived_dim[kv.first], 1, kMaxSignalDimension);
  }

  SyncRouterEquipotentialNets();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  emit StatusMessageRequested(QStringLiteral("模型已更新 (Ctrl+D)"));
}

void CanvasWidget::SetShowSignalDimensions(bool enabled) {
  if (canvas_model_.show_signal_dimensions() == enabled) return;
  canvas_model_.set_show_signal_dimensions(enabled);
  backdrop_valid_ = false;
  update();
  emit StatusChanged();
}

void CanvasWidget::SetHideAutomaticBlockNames(bool enabled) {
  if (canvas_model_.hide_automatic_block_names() == enabled) return;
  canvas_model_.set_hide_automatic_block_names(enabled);
  backdrop_valid_ = false;
  update();
  emit StatusChanged();
}

void CanvasWidget::SetBlockNameVisibilityMode(localroute::Id block_id,
                                              int mode) {
  if (GuardCanvasLocked()) return;
  if (!ActiveView().all_blocks().count(block_id)) return;
  CanvasBlockState before_vis = canvas_model_.EnsureBlock(block_id, "Block");
  CanvasBlockState after_vis = before_vis;
  if (mode == 1) {
    after_vis.force_show_name = true;
    after_vis.force_hide_name = false;
  } else if (mode == 2) {
    after_vis.force_show_name = false;
    after_vis.force_hide_name = true;
  } else {
    after_vis.force_show_name = false;
    after_vis.force_hide_name = false;
  }
  if (before_vis.force_show_name == after_vis.force_show_name &&
      before_vis.force_hide_name == after_vis.force_hide_name) {
    return;
  }
  canvas_model_.EnsureBlock(block_id, after_vis.name) = after_vis;
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kFormatBlocks;
  cmd.block_visuals.emplace_back(block_id, before_vis);
  cmd.after_block_visuals.emplace_back(block_id, after_vis);
  PushEditPayload(std::move(cmd),
                  QStringLiteral("Change Block Name Visibility"));
  backdrop_valid_ = false;
  update();
  emit StatusChanged();
  emit SelectionChanged();
}

void CanvasWidget::SetCanvasLocked(bool locked) {
  if (canvas_locked_ == locked) return;
  canvas_locked_ = locked;
  if (canvas_locked_) {
    CancelInlineEdit();
    if (drag_kind_ != DragKind::kNone && drag_kind_ != DragKind::kPan) {
      CancelActiveDrag();
    }
    if (click_connect_active_) {
      CancelPortClickConnect();
    }
    ExitFormatPainter();
    if (bus_element_picker_) bus_element_picker_->hide();
    if (edit_time_popup_) edit_time_popup_->hide();
    has_drop_ghost_ = false;
  }
  if (editor_palette_) editor_palette_->SetCanvasLocked(canvas_locked_);
  backdrop_valid_ = false;
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  emit SelectionChanged();
}

bool CanvasWidget::GuardCanvasLocked() {
  if (!canvas_locked_) return false;
  emit StatusMessageRequested(
      QStringLiteral("画布已锁定（只读）：请先解锁后再编辑"));
  return true;
}
