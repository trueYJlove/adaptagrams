// Implements versioned JSON project serialization, migration, and file I/O.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#include "canvas/core/model_serializer.h"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonParseError>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <thread>
#include <unordered_set>

#include "atomic_file.h"
#include "canvas/core/theme_config.h"

namespace canvas::core {
namespace {

QString ToQStr(const std::string& s) {
  return QString::fromUtf8(s.data(), static_cast<int>(s.size()));
}

std::string FromQStr(const QString& s) {
  const QByteArray u8 = s.toUtf8();
  return std::string(u8.constData(), static_cast<std::size_t>(u8.size()));
}

// Missing collections are supported by earlier writers. An explicit wrong
// type (including null) is not an empty list; accepting it loses data on save.
bool CheckArrays(const QJsonObject& object, std::initializer_list<QString> keys,
                 std::string* error) {
  for (const auto& key : keys) {
    const auto value = object.value(key);
    if (!value.isUndefined() && !value.isArray()) {
      if (error) *error = "expected array: " + FromQStr(key);
      return false;
    }
  }
  return true;
}

bool CheckSignalCollections(const QJsonObject& entry, std::string* error) {
  const auto visual = entry.value(QStringLiteral("visual"));
  if (visual.isUndefined()) return true;
  if (!visual.isObject()) {
    if (error) *error = "invalid signal visual";
    return false;
  }
  return CheckArrays(
      visual.toObject(),
      {QStringLiteral("extra_labels"), QStringLiteral("bus_leaf_values"),
       QStringLiteral("selected_bus_leaves")},
      error);
}

// Apply the same sparse-ID range on both sides of the file boundary. Link
// collisions from legacy writers are repairable only if enough IDs remain.
bool CheckProjectIds(const SerializedProject& project, std::string* error) {
  using localroute::Id;
  const auto fail = [error](const char* kind) {
    if (error) *error = std::string("invalid or exhausted ") + kind + " id";
    return false;
  };
  const auto valid_page = [](Id id) {
    return id == 0 || PageIdCounters::CanAllocate(id);
  };
  if (!valid_page(project.active_page_id) ||
      !std::all_of(project.navigation_stack.begin(),
                   project.navigation_stack.end(), valid_page))
    return fail("navigation page");
  for (const auto& mark : project.model_viewmarks) {
    if (!valid_page(mark.page_id) ||
        !std::all_of(mark.navigation_stack.begin(), mark.navigation_stack.end(),
                     valid_page))
      return fail("viewmark page");
  }
  for (const auto& page : project.pages) {
    if (!valid_page(page.page_id)) return fail("page");
    for (const auto& block : page.blocks)
      if (!PageIdCounters::CanAllocate(block.id)) return fail("block");
    std::unordered_set<Id> used_conn_ids;
    for (const auto& conn : page.conns) {
      if (!PageIdCounters::CanAllocate(conn.id) ||
          !used_conn_ids.insert(conn.id).second)
        return fail("connector");
    }
    for (const auto& stub : page.model.dangling_signals()) {
      if (!PageIdCounters::CanAllocate(stub.id) ||
          !used_conn_ids.insert(stub.id).second)
        return fail("dangling signal");
    }
    std::unordered_set<Id> owned;
    Id next = 1;
    std::uint64_t repairs = 0;
    for (const auto& note : page.model.annotations()) {
      if (!PageIdCounters::CanAllocate(note.id) ||
          !owned.insert(note.id).second)
        return fail("annotation");
      next = std::max(next, note.id + 1);
    }
    for (const auto& note : page.model.annotations()) {
      for (const auto& link : note.connectors) {
        if (!PageIdCounters::CanAllocate(link.id))
          return fail("annotation link");
        next = std::max(next, link.id + 1);
        if (!owned.insert(link.id).second) ++repairs;
      }
    }
    if (!PageIdCounters::CanAllocate(next, repairs))
      return fail("annotation link");
  }
  return true;
}

constexpr double kMaxSafeJsonInt = 9007199254740991.0;
constexpr qint64 kMaxProjectFileBytes = 64 * 1024 * 1024;
constexpr double kMaxFiniteCoord = 1e7;

double ReadFiniteDouble(const QJsonValue& v, double fallback,
                        double min_v = -kMaxFiniteCoord,
                        double max_v = kMaxFiniteCoord) {
  if (!v.isDouble()) return fallback;
  const double d = v.toDouble();
  if (!std::isfinite(d)) return fallback;
  return std::clamp(d, min_v, max_v);
}

template <typename UInt>
bool ReadBoundedUnsigned(const QJsonValue& v, UInt fallback, UInt* out) {
  if (v.isUndefined() || v.isNull()) {
    *out = fallback;
    return true;
  }
  if (!v.isDouble()) {
    return false;
  }
  const double d = v.toDouble();
  const double max_allowed =
      std::min(kMaxSafeJsonInt,
               static_cast<double>(std::numeric_limits<UInt>::max()));
  if (!std::isfinite(d) || d < 0.0 || d > max_allowed || std::floor(d) != d) {
    return false;
  }
  *out = static_cast<UInt>(d);
  return true;
}

template <typename UInt>
UInt ReadUnsignedOrDefault(const QJsonValue& v, UInt fallback) {
  UInt out = fallback;
  return ReadBoundedUnsigned<UInt>(v, fallback, &out) ? out : fallback;
}

template <typename EnumT>
EnumT ReadBoundedEnum(const QJsonValue& v, EnumT fallback, EnumT min_v,
                      EnumT max_v) {
  const int raw = v.toInt(static_cast<int>(fallback));
  if (raw < static_cast<int>(min_v) || raw > static_cast<int>(max_v)) {
    return fallback;
  }
  return static_cast<EnumT>(raw);
}

QJsonObject RectToJson(const localroute::Rect& r) {
  QJsonObject obj;
  obj.insert(QStringLiteral("l"), r.l);
  obj.insert(QStringLiteral("t"), r.t);
  obj.insert(QStringLiteral("r"), r.r);
  obj.insert(QStringLiteral("b"), r.b);
  return obj;
}

localroute::Rect RectFromJson(const QJsonObject& obj) {
  const double l = ReadFiniteDouble(obj.value(QStringLiteral("l")), 0.0);
  const double t = ReadFiniteDouble(obj.value(QStringLiteral("t")), 0.0);
  const double r = ReadFiniteDouble(obj.value(QStringLiteral("r")), l + 60.0);
  const double b = ReadFiniteDouble(obj.value(QStringLiteral("b")), t + 40.0);
  return localroute::Rect{std::min(l, r), std::min(t, b), std::max(l, r),
                          std::max(t, b)};
}

QJsonArray PointsToJson(const std::vector<localroute::Point>& pts) {
  QJsonArray arr;
  for (const auto& pt : pts) {
    QJsonObject o;
    o.insert(QStringLiteral("x"), pt.x);
    o.insert(QStringLiteral("y"), pt.y);
    arr.append(o);
  }
  return arr;
}

std::vector<localroute::Point> PointsFromJson(const QJsonArray& arr) {
  std::vector<localroute::Point> pts;
  pts.reserve(static_cast<std::size_t>(arr.size()));
  for (const auto& v : arr) {
    if (!v.isObject()) continue;
    const QJsonObject o = v.toObject();
    const QJsonValue xv = o.value(QStringLiteral("x"));
    const QJsonValue yv = o.value(QStringLiteral("y"));
    if (!xv.isDouble() || !yv.isDouble()) continue;
    const double x = xv.toDouble();
    const double y = yv.toDouble();
    if (!std::isfinite(x) || !std::isfinite(y)) continue;
    pts.push_back({std::clamp(x, -kMaxFiniteCoord, kMaxFiniteCoord),
                   std::clamp(y, -kMaxFiniteCoord, kMaxFiniteCoord)});
  }
  return pts;
}

QJsonObject SignalVisualToJson(const CanvasSignalState& s) {
  QJsonObject o;
  o.insert(QStringLiteral("z_order"), static_cast<double>(s.z_order));
  o.insert(QStringLiteral("type"), static_cast<int>(s.type));
  o.insert(QStringLiteral("domain"), static_cast<int>(s.domain));
  o.insert(QStringLiteral("breakpoint"), static_cast<int>(s.breakpoint));
  o.insert(QStringLiteral("value_state"), static_cast<int>(s.value_state));
  o.insert(QStringLiteral("name"), ToQStr(s.name));
  o.insert(QStringLiteral("sample_time"), ToQStr(s.sample_time));
  o.insert(QStringLiteral("value_text"), ToQStr(s.value_text));
  o.insert(QStringLiteral("label_t"), s.label_t);
  o.insert(QStringLiteral("label_dx"), s.label_dx);
  o.insert(QStringLiteral("label_dy"), s.label_dy);
  o.insert(QStringLiteral("label_offset_custom"), s.label_offset_custom);
  o.insert(QStringLiteral("logged"), s.logged);
  o.insert(QStringLiteral("test_point"), s.test_point);
  o.insert(QStringLiteral("visible_name"), s.visible_name);
  o.insert(QStringLiteral("simulation_value_visible"),
           s.simulation_value_visible);
  o.insert(QStringLiteral("is_diagonal_manual"), s.is_diagonal_manual);
  o.insert(QStringLiteral("signal_dimension"), s.signal_dimension);
  if (!s.extra_labels.empty()) {
    QJsonArray labels;
    for (const auto& [text, fraction] : s.extra_labels) {
      QJsonObject label;
      label.insert(QStringLiteral("text"), ToQStr(text));
      label.insert(QStringLiteral("t"), fraction);
      labels.append(label);
    }
    o.insert(QStringLiteral("extra_labels"), labels);
  }
  if (!s.bus_leaf_values.empty()) {
    QJsonArray leaves;
    for (const auto& kv : s.bus_leaf_values) {
      QJsonObject lo;
      lo.insert(QStringLiteral("k"), ToQStr(kv.first));
      lo.insert(QStringLiteral("v"), ToQStr(kv.second));
      leaves.append(lo);
    }
    o.insert(QStringLiteral("bus_leaf_values"), leaves);
  }
  if (!s.selected_bus_leaves.empty()) {
    QJsonArray sel;
    for (const std::string& leaf : s.selected_bus_leaves) {
      sel.append(ToQStr(leaf));
    }
    o.insert(QStringLiteral("selected_bus_leaves"), sel);
  }
  if (s.show_only_selected_leaves) {
    o.insert(QStringLiteral("show_only_selected_leaves"), true);
  }
  return o;
}

CanvasSignalState SignalVisualFromJson(const QJsonObject& o) {
  CanvasSignalState s;
  s.z_order = ReadUnsignedOrDefault<std::uint64_t>(
      o.value(QStringLiteral("z_order")), 1);
  s.type = ReadBoundedEnum<SignalType>(o.value(QStringLiteral("type")),
                                       SignalType::kScalar, SignalType::kScalar,
                                       SignalType::kPhysical);
  s.domain = ReadBoundedEnum<PhysicalDomain>(
      o.value(QStringLiteral("domain")), PhysicalDomain::kNone,
      PhysicalDomain::kNone, PhysicalDomain::kTwoPhase);
  s.breakpoint = ReadBoundedEnum<BreakpointState>(
      o.value(QStringLiteral("breakpoint")), BreakpointState::kNone,
      BreakpointState::kNone, BreakpointState::kInvalid);
  s.value_state = ReadBoundedEnum<PortValueState>(
      o.value(QStringLiteral("value_state")), PortValueState::kNone,
      PortValueState::kNone, PortValueState::kUnavailable);
  s.name = FromQStr(o.value(QStringLiteral("name")).toString());
  s.sample_time = FromQStr(o.value(QStringLiteral("sample_time")).toString());
  s.value_text = FromQStr(o.value(QStringLiteral("value_text")).toString());
  s.label_t = o.value(QStringLiteral("label_t")).toDouble(0.5);
  s.label_dx = o.value(QStringLiteral("label_dx")).toDouble(0.0);
  s.label_dy = o.value(QStringLiteral("label_dy")).toDouble(-10.0);
  s.label_offset_custom =
      o.value(QStringLiteral("label_offset_custom")).toBool(false);
  s.logged = o.value(QStringLiteral("logged")).toBool(false);
  s.test_point = o.value(QStringLiteral("test_point")).toBool(false);
  s.visible_name = o.value(QStringLiteral("visible_name")).toBool(false);
  s.simulation_value_visible =
      o.value(QStringLiteral("simulation_value_visible")).toBool(false);
  s.is_diagonal_manual =
      o.value(QStringLiteral("is_diagonal_manual")).toBool(false);
  s.signal_dimension =
      std::max(1, o.value(QStringLiteral("signal_dimension")).toInt(1));
  for (const auto& value : o.value(QStringLiteral("extra_labels")).toArray()) {
    const QJsonObject label = value.toObject();
    const auto text = label.value(QStringLiteral("text"));
    const auto fraction = label.value(QStringLiteral("t"));
    if (text.isString() && fraction.isDouble() &&
        std::isfinite(fraction.toDouble())) {
      s.extra_labels.emplace_back(FromQStr(text.toString()),
                                  std::clamp(fraction.toDouble(), 0.0, 1.0));
    }
  }
  const QJsonArray leaves =
      o.value(QStringLiteral("bus_leaf_values")).toArray();
  for (const auto& lv : leaves) {
    const QJsonObject lo = lv.toObject();
    s.bus_leaf_values.emplace_back(
        FromQStr(lo.value(QStringLiteral("k")).toString()),
        FromQStr(lo.value(QStringLiteral("v")).toString()));
  }
  for (const auto& sv :
       o.value(QStringLiteral("selected_bus_leaves")).toArray()) {
    s.selected_bus_leaves.insert(FromQStr(sv.toString()));
  }
  s.show_only_selected_leaves =
      o.value(QStringLiteral("show_only_selected_leaves")).toBool(false);
  return s;
}

QJsonObject ViewmarkToJson(const Viewmark& vm) {
  QJsonObject o;
  o.insert(QStringLiteral("id"), ToQStr(vm.id));
  o.insert(QStringLiteral("name"), ToQStr(vm.name));
  o.insert(QStringLiteral("is_model"), vm.is_model);
  o.insert(QStringLiteral("dimmed"), vm.dimmed);
  o.insert(QStringLiteral("page_id"), static_cast<double>(vm.page_id));
  QJsonArray stack;
  for (localroute::Id pid : vm.navigation_stack) {
    stack.append(static_cast<double>(pid));
  }
  o.insert(QStringLiteral("navigation_stack"), stack);
  o.insert(QStringLiteral("zoom"), vm.zoom);
  o.insert(QStringLiteral("pan_x"), vm.pan_x);
  o.insert(QStringLiteral("pan_y"), vm.pan_y);
  if (!vm.thumbnail_png_base64.empty()) {
    o.insert(QStringLiteral("thumbnail_png_base64"),
             ToQStr(vm.thumbnail_png_base64));
  }
  return o;
}

Viewmark ViewmarkFromJson(const QJsonObject& o) {
  Viewmark vm;
  vm.id = FromQStr(o.value(QStringLiteral("id")).toString());
  vm.name = FromQStr(o.value(QStringLiteral("name")).toString());
  vm.is_model = o.value(QStringLiteral("is_model")).toBool(false);
  vm.dimmed = o.value(QStringLiteral("dimmed")).toBool(false);
  vm.page_id =
      ReadUnsignedOrDefault<localroute::Id>(o.value(QStringLiteral("page_id")), 0);
  for (const auto& sv : o.value(QStringLiteral("navigation_stack")).toArray()) {
    localroute::Id pid = 0;
    if (ReadBoundedUnsigned<localroute::Id>(sv, 0, &pid)) {
      vm.navigation_stack.push_back(pid);
    }
  }
  vm.zoom = o.value(QStringLiteral("zoom")).toDouble(1.0);
  vm.pan_x = o.value(QStringLiteral("pan_x")).toDouble(0.0);
  vm.pan_y = o.value(QStringLiteral("pan_y")).toDouble(0.0);
  vm.thumbnail_png_base64 =
      FromQStr(o.value(QStringLiteral("thumbnail_png_base64")).toString());
  return vm;
}

}  // namespace

bool SchemaMigrator::MigrateToLatest(QJsonObject* root, std::string* error) {
  if (!root) {
    if (error) *error = "null json object";
    return false;
  }
  // Only an absent key denotes an unversioned project. A malformed explicit
  // version must never fall back to the legacy reader.
  const auto key = QStringLiteral("schema_version");
  const auto version = root->value(key);
  const int ver = version.isUndefined() ? 0 : version.toInt(-1);
  if (ver < 0) {
    if (error)
      *error = "invalid schema_version: expected a non-negative integer";
    return false;
  }
  if (ver > SerializedProject::kCurrentSchemaVersion) {
    if (error) {
      *error = "unsupported schema_version " + std::to_string(ver) +
               " (maximum supported: " +
               std::to_string(SerializedProject::kCurrentSchemaVersion) +
               "); open this project with a newer version of the application";
    }
    return false;
  }
  if (!root->value(QStringLiteral("pages")).isArray()) {
    if (error) *error = "missing pages array";
    return false;
  }
  // Some v1 writers already emitted extra_labels and is_branch_anchor.
  // The field readers supply defaults only when absent; keep existing values.
  if (ver < SerializedProject::kCurrentSchemaVersion) {
    root->insert(key, SerializedProject::kCurrentSchemaVersion);
  }
  return true;
}

QJsonObject ModelSerializer::ToJson(const SerializedProject& project) {
  QJsonObject root;
  root.insert(QStringLiteral("schema_version"),
              SerializedProject::kCurrentSchemaVersion);
  root.insert(QStringLiteral("app_version"), ToQStr(project.app_version));
  root.insert(QStringLiteral("active_page_id"),
              static_cast<double>(project.active_page_id));
  std::vector<std::string> rates(project.sample_time_filter.begin(),
                                 project.sample_time_filter.end());
  std::sort(rates.begin(), rates.end());
  QJsonArray filter;
  for (const auto& rate : rates) filter.append(ToQStr(rate));
  root.insert(QStringLiteral("sample_time_filter"), filter);
  QJsonArray nav_arr;
  for (localroute::Id id : project.navigation_stack) {
    nav_arr.append(static_cast<double>(id));
  }
  root.insert(QStringLiteral("navigation_stack"), nav_arr);

  QJsonArray pages_arr;
  for (const SerializedPage& page : project.pages) {
    QJsonObject po;
    po.insert(QStringLiteral("page_id"), static_cast<double>(page.page_id));
    po.insert(QStringLiteral("name"), ToQStr(page.name));
    po.insert(QStringLiteral("zoom"), page.zoom);
    po.insert(QStringLiteral("pan_x"), page.pan_x);
    po.insert(QStringLiteral("pan_y"), page.pan_y);
    po.insert(QStringLiteral("show_signal_dimensions"),
              page.model.show_signal_dimensions());
    po.insert(QStringLiteral("hide_automatic_block_names"),
              page.model.hide_automatic_block_names());

    QJsonArray blocks_arr;
    for (const localroute::Block& b : page.blocks) {
      QJsonObject bo;
      bo.insert(QStringLiteral("id"), static_cast<double>(b.id));
      bo.insert(QStringLiteral("rect"), RectToJson(b.rect));
      QJsonArray pins_arr;
      for (const localroute::Pin& p : b.pins) {
        QJsonObject pino;
        pino.insert(QStringLiteral("id"), static_cast<double>(p.id));
        pino.insert(QStringLiteral("x"), p.x);
        pino.insert(QStringLiteral("y"), p.y);
        pino.insert(QStringLiteral("dirs"), static_cast<int>(p.dirs));
        pins_arr.append(pino);
      }
      bo.insert(QStringLiteral("pins"), pins_arr);
      if (const CanvasBlockState* vis = page.model.FindBlock(b.id)) {
        QJsonObject vo;
        vo.insert(QStringLiteral("type_id"), ToQStr(vis->type_id));
        vo.insert(QStringLiteral("kind"), static_cast<int>(vis->kind));
        vo.insert(QStringLiteral("shape"), static_cast<int>(vis->shape));
        vo.insert(QStringLiteral("name"), ToQStr(vis->name));
        vo.insert(QStringLiteral("main_parameter"),
                  ToQStr(vis->main_parameter));
        vo.insert(QStringLiteral("key_parameter_name"),
                  ToQStr(vis->key_parameter_name));
        vo.insert(QStringLiteral("overflow_placeholder"),
                  ToQStr(vis->overflow_placeholder));
        vo.insert(QStringLiteral("sample_time"), ToQStr(vis->sample_time));
        vo.insert(QStringLiteral("tag"), ToQStr(vis->tag));
        vo.insert(QStringLiteral("font_family"), ToQStr(vis->font_family));
        vo.insert(QStringLiteral("font_size"), vis->font_size);
        vo.insert(QStringLiteral("z_order"),
                  static_cast<double>(vis->z_order));
        vo.insert(QStringLiteral("foreground_color"),
                  static_cast<double>(vis->foreground_color));
        vo.insert(QStringLiteral("fill_color"),
                  static_cast<double>(vis->fill_color));
        vo.insert(QStringLiteral("shadow_color"),
                  static_cast<double>(vis->shadow_color));
        vo.insert(QStringLiteral("domain"), static_cast<int>(vis->domain));
        if (vis->secondary_domain != PhysicalDomain::kNone) {
          vo.insert(QStringLiteral("secondary_domain"),
                    static_cast<int>(vis->secondary_domain));
        }
        if (!vis->physical_signal_pins.empty()) {
          QJsonArray ps_arr;
          for (const auto& pkv : vis->physical_signal_pins) {
            if (pkv.second) {
              ps_arr.append(static_cast<double>(pkv.first));
            }
          }
          vo.insert(QStringLiteral("physical_signal_pins"), ps_arr);
        }
        vo.insert(QStringLiteral("name_placement"),
                  static_cast<int>(vis->name_placement));
        vo.insert(QStringLiteral("port_label_mode"),
                  static_cast<int>(vis->port_label_mode));
        vo.insert(QStringLiteral("quarter_turns"), vis->quarter_turns);
        vo.insert(QStringLiteral("flipped"), vis->flipped);
        vo.insert(QStringLiteral("generated_name"), vis->generated_name);
        vo.insert(QStringLiteral("manually_renamed"), vis->manually_renamed);
        vo.insert(QStringLiteral("force_show_name"), vis->force_show_name);
        vo.insert(QStringLiteral("force_hide_name"), vis->force_hide_name);
        vo.insert(QStringLiteral("supports_inline_value"),
                  vis->supports_inline_value);
        vo.insert(QStringLiteral("commented_out"), vis->commented_out);
        vo.insert(QStringLiteral("commented_through"), vis->commented_through);
        vo.insert(QStringLiteral("content_preview_enabled"),
                  vis->content_preview_enabled);
        vo.insert(QStringLiteral("shadow_enabled"), vis->shadow_enabled);
        vo.insert(QStringLiteral("show_shadow_accent"),
                  vis->show_shadow_accent);
        vo.insert(QStringLiteral("opaque_mask"), vis->opaque_mask);
        vo.insert(QStringLiteral("has_mask"), vis->has_mask);
        vo.insert(QStringLiteral("has_custom_mask_image"),
                  vis->has_custom_mask_image);
        vo.insert(QStringLiteral("no_read_or_write"), vis->no_read_or_write);
        vo.insert(QStringLiteral("protected_or_unloaded_model"),
                  vis->protected_or_unloaded_model);
        vo.insert(QStringLiteral("bus_compact_notation"),
                  vis->bus_compact_notation);
        if (std::isfinite(vis->voltage_level_kv) &&
            vis->voltage_level_kv > 0.0) {
          vo.insert(QStringLiteral("voltage_level_kv"),
                    vis->voltage_level_kv);
        }
        if (vis->substation_group_id != 0) {
          vo.insert(QStringLiteral("substation_group_id"),
                    static_cast<double>(vis->substation_group_id));
        }
        if (!vis->busbar_auto_resize || vis->kind == BlockKind::kBusbar ||
            vis->shape == BlockShape::kBusbar) {
          vo.insert(QStringLiteral("busbar_auto_resize"),
                    vis->busbar_auto_resize);
        }
        QJsonArray pls;
        for (const PortElementLabel& pl : vis->port_labels) {
          QJsonObject plo;
          plo.insert(QStringLiteral("pin_id"),
                     static_cast<double>(pl.pin_id));
          plo.insert(QStringLiteral("port_name"), ToQStr(pl.port_name));
          plo.insert(QStringLiteral("element_name"), ToQStr(pl.element_name));
          plo.insert(QStringLiteral("expanded"), pl.expanded);
          pls.append(plo);
        }
        vo.insert(QStringLiteral("port_labels"), pls);
        bo.insert(QStringLiteral("visual"), vo);
      }
      blocks_arr.append(bo);
    }
    po.insert(QStringLiteral("blocks"), blocks_arr);

    QJsonArray conns_arr;
    for (const localroute::Conn& c : page.conns) {
      QJsonObject co;
      co.insert(QStringLiteral("id"), static_cast<double>(c.id));
      co.insert(QStringLiteral("src"), static_cast<double>(c.src));
      co.insert(QStringLiteral("sp"), static_cast<double>(c.sp));
      co.insert(QStringLiteral("dst"), static_cast<double>(c.dst));
      co.insert(QStringLiteral("dp"), static_cast<double>(c.dp));
      if (const CanvasSignalState* sig = page.model.FindSignal(c.id)) {
        co.insert(QStringLiteral("visual"), SignalVisualToJson(*sig));
      }
      conns_arr.append(co);
    }
    po.insert(QStringLiteral("conns"), conns_arr);

    QJsonArray routes_arr;
    for (const auto& rkv : page.routes) {
      QJsonObject ro;
      ro.insert(QStringLiteral("id"), static_cast<double>(rkv.first));
      ro.insert(QStringLiteral("status"), static_cast<int>(rkv.second.status));
      ro.insert(QStringLiteral("user_modified"), rkv.second.user_modified);
      ro.insert(QStringLiteral("points"), PointsToJson(rkv.second.points));
      routes_arr.append(ro);
    }
    po.insert(QStringLiteral("routes"), routes_arr);

    QJsonArray anns_arr;
    for (const CanvasAnnotation& a : page.model.annotations()) {
      QJsonObject ao;
      ao.insert(QStringLiteral("id"), static_cast<double>(a.id));
      ao.insert(QStringLiteral("kind"), static_cast<int>(a.kind));
      ao.insert(QStringLiteral("rect"), RectToJson(a.rect));
      ao.insert(QStringLiteral("text"), ToQStr(a.text));
      ao.insert(QStringLiteral("color"), static_cast<double>(a.color));
      ao.insert(QStringLiteral("z_order"), static_cast<double>(a.z_order));
      ao.insert(QStringLiteral("font_family"), ToQStr(a.font_family));
      ao.insert(QStringLiteral("font_size"), a.font_size);
      ao.insert(QStringLiteral("rich_text_html"), a.rich_text_html);
      ao.insert(QStringLiteral("tex_enabled"), a.tex_enabled);
      ao.insert(QStringLiteral("link_url"), ToQStr(a.link_url));
      QJsonArray conns_a;
      for (const AnnotationConnector& ac : a.connectors) {
        QJsonObject aco;
        aco.insert(QStringLiteral("id"), static_cast<double>(ac.id));
        aco.insert(QStringLiteral("target_block_id"),
                   static_cast<double>(ac.target_block_id));
        aco.insert(QStringLiteral("target_area_id"),
                   static_cast<double>(ac.target_area_id));
        aco.insert(QStringLiteral("fx"), ac.fallback_point.x);
        aco.insert(QStringLiteral("fy"), ac.fallback_point.y);
        conns_a.append(aco);
      }
      ao.insert(QStringLiteral("connectors"), conns_a);
      anns_arr.append(ao);
    }
    po.insert(QStringLiteral("annotations"), anns_arr);

    QJsonArray dang_arr;
    for (const CanvasDanglingSignal& d : page.model.dangling_signals()) {
      QJsonObject d_o;
      d_o.insert(QStringLiteral("id"), static_cast<double>(d.id));
      d_o.insert(QStringLiteral("attached_block_id"),
                 static_cast<double>(d.attached_block_id));
      d_o.insert(QStringLiteral("attached_pin_id"),
                 static_cast<double>(d.attached_pin_id));
      d_o.insert(QStringLiteral("z_order"), static_cast<double>(d.z_order));
      d_o.insert(QStringLiteral("attached_at_start"), d.attached_at_start);
      d_o.insert(QStringLiteral("is_output_free_end"), d.is_output_free_end);
      if (d.is_branch_anchor) {
        d_o.insert(QStringLiteral("is_branch_anchor"), true);
      }
      d_o.insert(QStringLiteral("points"), PointsToJson(d.points));
      d_o.insert(QStringLiteral("visual"), SignalVisualToJson(d.visual));
      dang_arr.append(d_o);
    }
    po.insert(QStringLiteral("dangling_signals"), dang_arr);
    pages_arr.append(po);
  }
  root.insert(QStringLiteral("pages"), pages_arr);

  QJsonArray vms_arr;
  for (const Viewmark& vm : project.model_viewmarks) {
    vms_arr.append(ViewmarkToJson(vm));
  }
  root.insert(QStringLiteral("model_viewmarks"), vms_arr);
  return root;
}

bool ModelSerializer::FromJson(const QJsonObject& raw_root,
                               SerializedProject* out, std::string* error) {
  if (!out) {
    if (error) *error = "null output";
    return false;
  }
  QJsonObject root = raw_root;
  if (!SchemaMigrator::MigrateToLatest(&root, error)) {
    return false;
  }

  SerializedProject proj;
  if (!CheckArrays(root,
                   {QStringLiteral("navigation_stack"),
                    QStringLiteral("sample_time_filter"),
                    QStringLiteral("model_viewmarks")},
                   error))
    return false;
  proj.app_version =
      FromQStr(root.value(QStringLiteral("app_version")).toString("1.0.0"));
  if (!ReadBoundedUnsigned<localroute::Id>(
          root.value(QStringLiteral("active_page_id")), 0,
          &proj.active_page_id)) {
    if (error) *error = "invalid active_page_id";
    return false;
  }
  for (const auto& nv :
       root.value(QStringLiteral("navigation_stack")).toArray()) {
    localroute::Id nav_id = 0;
    if (!ReadBoundedUnsigned<localroute::Id>(nv, 0, &nav_id)) {
      if (error) *error = "invalid navigation_stack id";
      return false;
    }
    proj.navigation_stack.push_back(nav_id);
  }

  for (const auto& rate :
       root.value(QStringLiteral("sample_time_filter")).toArray()) {
    if (rate.isString())
      proj.sample_time_filter.insert(FromQStr(rate.toString()));
  }

  std::uint64_t next_legacy_id = 0;
  std::unordered_set<localroute::Id> page_ids;
  for (const auto& pv : root.value(QStringLiteral("pages")).toArray()) {
    if (!pv.isObject()) {
      if (error) *error = "invalid page entry";
      return false;
    }
    const QJsonObject po = pv.toObject();
    if (!CheckArrays(po,
                     {QStringLiteral("blocks"), QStringLiteral("conns"),
                      QStringLiteral("routes"), QStringLiteral("annotations"),
                      QStringLiteral("dangling_signals")},
                     error))
      return false;
    SerializedPage page;
    if (!ReadBoundedUnsigned<localroute::Id>(po.value(QStringLiteral("page_id")),
                                             0, &page.page_id)) {
      if (error) *error = "invalid page_id";
      return false;
    }
    if (!page_ids.insert(page.page_id).second) {
      if (error) *error = "duplicate page_id";
      return false;
    }
    page.name = FromQStr(po.value(QStringLiteral("name")).toString("Model"));
    // File domain spans every supported configuration. The active camera
    // applies the user's own zoom interval when activating the page.
    page.zoom =
        ReadFiniteDouble(po.value(QStringLiteral("zoom")), 1.0, 0.01, 100.0);
    page.pan_x = ReadFiniteDouble(po.value(QStringLiteral("pan_x")), 0.0);
    page.pan_y = ReadFiniteDouble(po.value(QStringLiteral("pan_y")), 0.0);
    page.model.set_show_signal_dimensions(
        po.value(QStringLiteral("show_signal_dimensions")).toBool(false));
    page.model.set_hide_automatic_block_names(
        po.value(QStringLiteral("hide_automatic_block_names")).toBool(true));

    localroute::Id legacy_zero = 0;
    std::unordered_set<localroute::Id> block_ids;
    for (const auto& bv : po.value(QStringLiteral("blocks")).toArray()) {
      if (!bv.isObject()) {
        if (error) *error = "invalid block entry";
        return false;
      }
      const QJsonObject bo = bv.toObject();
      if (!CheckArrays(bo, {QStringLiteral("pins")}, error)) return false;
      if (bo.contains(QStringLiteral("visual")) &&
          !bo.value(QStringLiteral("visual")).isObject()) {
        if (error) *error = "invalid block visual";
        return false;
      }
      localroute::Block blk;
      const auto id = bo.value(QStringLiteral("id"));
      if (!id.isDouble() ||
          !ReadBoundedUnsigned<localroute::Id>(id, 0, &blk.id) ||
          !block_ids.insert(blk.id).second) {
        if (error) *error = "invalid or duplicate block id";
        return false;
      }
      if (blk.id == 0) {
        // Pre-fix control presets could serialize a real block 0. Only
        // relocate that explicit ID, not the page ID or null references.
        if (!next_legacy_id) {
          std::uint64_t first_free = 1;
          for (const auto& entry :
               root.value(QStringLiteral("pages")).toArray()) {
            const auto blocks =
                entry.toObject().value(QStringLiteral("blocks")).toArray();
            for (const auto& item : blocks) {
              const auto used = ReadUnsignedOrDefault<localroute::Id>(
                  item.toObject().value(QStringLiteral("id")), 0);
              first_free = std::max(first_free, std::uint64_t{used} + 1);
            }
          }
          next_legacy_id = first_free;
        }
        if (next_legacy_id >= std::numeric_limits<localroute::Id>::max() - 1) {
          if (error) *error = "no free ID for legacy block 0";
          return false;
        }
        blk.id = legacy_zero = static_cast<localroute::Id>(next_legacy_id++);
      }
      localroute::Rect r = RectFromJson(bo.value(QStringLiteral("rect")).toObject());
      const double cx = (r.l + r.r) * 0.5;
      const double cy = (r.t + r.b) * 0.5;
      double bw = r.r - r.l;
      double bh = r.b - r.t;
      ClampBlockDimensions(&bw, &bh, ThemeTokens::kMinimumBlockSizePx);
      blk.rect = {cx - bw * 0.5, cy - bh * 0.5, cx + bw * 0.5, cy + bh * 0.5};

      std::unordered_set<localroute::Id> pin_ids;
      for (const auto& pinv : bo.value(QStringLiteral("pins")).toArray()) {
        if (!pinv.isObject()) {
          if (error) *error = "invalid pin entry";
          return false;
        }
        const QJsonObject pino = pinv.toObject();
        localroute::Pin p;
        if (!ReadBoundedUnsigned<localroute::Id>(pino.value(QStringLiteral("id")),
                                                 0, &p.id) ||
            !pin_ids.insert(p.id).second) {
          if (error) *error = "invalid or duplicate pin id";
          return false;
        }
        p.x = ReadFiniteDouble(pino.value(QStringLiteral("x")), 0.0, 0.0, 1.0);
        p.y = ReadFiniteDouble(pino.value(QStringLiteral("y")), 0.0, 0.0, 1.0);
        p.dirs = ReadUnsignedOrDefault<unsigned>(
            pino.value(QStringLiteral("dirs")), 0);
        if (p.id == 0 || p.id == 2147483647u || !p.dirs || (p.dirs & ~15u)) {
          if (error) {
            *error = "page " + std::to_string(page.page_id) + " block " +
                     std::to_string(blk.id) + " pin " + std::to_string(p.id) +
                     ": invalid id or dirs";
          }
          return false;
        }
        blk.pins.push_back(p);
      }
      page.blocks.push_back(blk);

      if (bo.contains(QStringLiteral("visual"))) {
        const QJsonObject vo = bo.value(QStringLiteral("visual")).toObject();
        if (!CheckArrays(vo,
                         {QStringLiteral("physical_signal_pins"),
                          QStringLiteral("port_labels")},
                         error))
          return false;
        CanvasBlockState& vis = page.model.EnsureBlock(
            blk.id, FromQStr(vo.value(QStringLiteral("name")).toString()));
        vis.type_id = FromQStr(vo.value(QStringLiteral("type_id")).toString());
        vis.kind = ReadBoundedEnum<BlockKind>(
            vo.value(QStringLiteral("kind")), BlockKind::kGeneric,
            BlockKind::kGeneric, BlockKind::kBusbar);
        vis.shape = ReadBoundedEnum<BlockShape>(
            vo.value(QStringLiteral("shape")), BlockShape::kStandardRect,
            BlockShape::kStandardRect, BlockShape::kBusbar);
        vis.main_parameter =
            FromQStr(vo.value(QStringLiteral("main_parameter")).toString());
        vis.key_parameter_name =
            FromQStr(vo.value(QStringLiteral("key_parameter_name")).toString());
        vis.overflow_placeholder = FromQStr(
            vo.value(QStringLiteral("overflow_placeholder")).toString());
        vis.sample_time =
            FromQStr(vo.value(QStringLiteral("sample_time")).toString());
        vis.tag = FromQStr(vo.value(QStringLiteral("tag")).toString());
        vis.font_family =
            FromQStr(vo.value(QStringLiteral("font_family")).toString());
        vis.font_size = vo.value(QStringLiteral("font_size")).toInt(10);
        vis.z_order = ReadUnsignedOrDefault<std::uint64_t>(
            vo.value(QStringLiteral("z_order")), 1);
        vis.foreground_color = ReadUnsignedOrDefault<std::uint32_t>(
            vo.value(QStringLiteral("foreground_color")), 0);
        vis.fill_color = ReadUnsignedOrDefault<std::uint32_t>(
            vo.value(QStringLiteral("fill_color")), 0);
        vis.shadow_color = ReadUnsignedOrDefault<std::uint32_t>(
            vo.value(QStringLiteral("shadow_color")), 0);
        vis.domain = ReadBoundedEnum<PhysicalDomain>(
            vo.value(QStringLiteral("domain")), PhysicalDomain::kNone,
            PhysicalDomain::kNone, PhysicalDomain::kTwoPhase);
        vis.secondary_domain = ReadBoundedEnum<PhysicalDomain>(
            vo.value(QStringLiteral("secondary_domain")), PhysicalDomain::kNone,
            PhysicalDomain::kNone, PhysicalDomain::kTwoPhase);
        for (const auto& psv :
             vo.value(QStringLiteral("physical_signal_pins")).toArray()) {
          localroute::Id ps_pin = 0;
          if (ReadBoundedUnsigned<localroute::Id>(psv, 0, &ps_pin)) {
            vis.physical_signal_pins[ps_pin] = true;
          }
        }
        vis.name_placement = ReadBoundedEnum<NamePlacement>(
            vo.value(QStringLiteral("name_placement")), NamePlacement::kBelow,
            NamePlacement::kAbove, NamePlacement::kRight);
        vis.port_label_mode = ReadBoundedEnum<PortLabelMode>(
            vo.value(QStringLiteral("port_label_mode")),
            PortLabelMode::kFromPortIcon, PortLabelMode::kFromPortIcon,
            PortLabelMode::kNone);
        vis.quarter_turns = vo.value(QStringLiteral("quarter_turns")).toInt(0);
        vis.flipped = vo.value(QStringLiteral("flipped")).toBool(false);
        vis.generated_name =
            vo.value(QStringLiteral("generated_name")).toBool(true);
        vis.manually_renamed =
            vo.value(QStringLiteral("manually_renamed")).toBool(false);
        vis.force_show_name =
            vo.value(QStringLiteral("force_show_name")).toBool(false);
        vis.force_hide_name =
            vo.value(QStringLiteral("force_hide_name")).toBool(false);
        vis.supports_inline_value =
            vo.value(QStringLiteral("supports_inline_value")).toBool(false);
        vis.commented_out =
            vo.value(QStringLiteral("commented_out")).toBool(false);
        vis.commented_through =
            vo.value(QStringLiteral("commented_through")).toBool(false);
        vis.content_preview_enabled =
            vo.value(QStringLiteral("content_preview_enabled")).toBool(true);
        vis.shadow_enabled =
            vo.value(QStringLiteral("shadow_enabled")).toBool(true);
        vis.show_shadow_accent =
            vo.value(QStringLiteral("show_shadow_accent")).toBool(false);
        vis.opaque_mask =
            vo.value(QStringLiteral("opaque_mask")).toBool(false);
        vis.has_mask = vo.value(QStringLiteral("has_mask")).toBool(false);
        vis.has_custom_mask_image =
            vo.value(QStringLiteral("has_custom_mask_image")).toBool(false);
        vis.no_read_or_write =
            vo.value(QStringLiteral("no_read_or_write")).toBool(false);
        vis.protected_or_unloaded_model =
            vo.value(QStringLiteral("protected_or_unloaded_model")).toBool(false);
        vis.bus_compact_notation =
            vo.value(QStringLiteral("bus_compact_notation")).toBool(false);
        const double v_kv =
            vo.value(QStringLiteral("voltage_level_kv")).toDouble(0.0);
        vis.voltage_level_kv =
            (std::isfinite(v_kv) && v_kv >= 0.0) ? v_kv : 0.0;
        vis.substation_group_id = ReadUnsignedOrDefault<localroute::Id>(
            vo.value(QStringLiteral("substation_group_id")), 0);
        vis.busbar_auto_resize =
            vo.value(QStringLiteral("busbar_auto_resize")).toBool(true);
        for (const auto& plv :
             vo.value(QStringLiteral("port_labels")).toArray()) {
          const QJsonObject plo = plv.toObject();
          PortElementLabel pl;
          pl.pin_id = ReadUnsignedOrDefault<localroute::Id>(
              plo.value(QStringLiteral("pin_id")), 0);
          pl.port_name =
              FromQStr(plo.value(QStringLiteral("port_name")).toString());
          pl.element_name =
              FromQStr(plo.value(QStringLiteral("element_name")).toString());
          pl.expanded = plo.value(QStringLiteral("expanded")).toBool(true);
          vis.port_labels.push_back(std::move(pl));
        }
      }
    }

    std::unordered_set<localroute::Id> conn_ids;
    for (const auto& cv : po.value(QStringLiteral("conns")).toArray()) {
      if (!cv.isObject()) {
        if (error) *error = "invalid conn entry";
        return false;
      }
      const QJsonObject co = cv.toObject();
      if (!CheckSignalCollections(co, error)) return false;
      localroute::Conn c;
      if (!ReadBoundedUnsigned<localroute::Id>(co.value(QStringLiteral("id")), 0,
                                               &c.id) ||
          !ReadBoundedUnsigned<localroute::Id>(co.value(QStringLiteral("src")), 0,
                                               &c.src) ||
          !ReadBoundedUnsigned<localroute::Id>(co.value(QStringLiteral("sp")), 0,
                                               &c.sp) ||
          !ReadBoundedUnsigned<localroute::Id>(co.value(QStringLiteral("dst")), 0,
                                               &c.dst) ||
          !ReadBoundedUnsigned<localroute::Id>(co.value(QStringLiteral("dp")), 0,
                                               &c.dp) ||
          c.id == 0 || !conn_ids.insert(c.id).second) {
        if (error) *error = "invalid or duplicate conn id";
        return false;
      }
      if (!co.value(QStringLiteral("src")).isDouble() ||
          !co.value(QStringLiteral("dst")).isDouble()) {
        if (error)
          *error = "page " + std::to_string(page.page_id) + " connector " +
                   std::to_string(c.id) + ": missing src/dst";
        return false;
      }
      if (c.src == 0) c.src = legacy_zero;
      if (c.dst == 0) c.dst = legacy_zero;
      page.conns.push_back(c);
      if (co.contains(QStringLiteral("visual"))) {
        page.model.EnsureSignal(c.id) =
            SignalVisualFromJson(co.value(QStringLiteral("visual")).toObject());
      }
    }

    for (const auto& rv : po.value(QStringLiteral("routes")).toArray()) {
      if (!rv.isObject()) {
        if (error) *error = "invalid route entry";
        return false;
      }
      const QJsonObject ro = rv.toObject();
      if (!CheckArrays(ro, {QStringLiteral("points")}, error)) return false;
      localroute::Id cid = 0;
      if (!ReadBoundedUnsigned<localroute::Id>(ro.value(QStringLiteral("id")), 0,
                                               &cid)) {
        if (error) *error = "invalid route id";
        return false;
      }
      localroute::Route rt;
      rt.status = ReadBoundedEnum<localroute::Status>(
          ro.value(QStringLiteral("status")), localroute::Status::kValid,
          localroute::Status::kValid, localroute::Status::kPending);
      rt.user_modified = ro.value(QStringLiteral("user_modified")).toBool(false);
      rt.points = PointsFromJson(ro.value(QStringLiteral("points")).toArray());
      page.routes.emplace_back(cid, std::move(rt));
    }

    for (const auto& av : po.value(QStringLiteral("annotations")).toArray()) {
      if (!av.isObject()) {
        if (error) *error = "invalid annotation entry";
        return false;
      }
      const QJsonObject ao = av.toObject();
      if (!CheckArrays(ao, {QStringLiteral("connectors")}, error)) return false;
      CanvasAnnotation ann;
      if (!ReadBoundedUnsigned<localroute::Id>(ao.value(QStringLiteral("id")), 0,
                                               &ann.id)) {
        if (error) *error = "invalid annotation id";
        return false;
      }
      ann.kind = ReadBoundedEnum<CanvasAnnotationKind>(
          ao.value(QStringLiteral("kind")), CanvasAnnotationKind::kMarkup,
          CanvasAnnotationKind::kArea, CanvasAnnotationKind::kImage);
      ann.rect = RectFromJson(ao.value(QStringLiteral("rect")).toObject());
      ann.text = FromQStr(ao.value(QStringLiteral("text")).toString());
      ann.color = ReadUnsignedOrDefault<std::uint32_t>(
          ao.value(QStringLiteral("color")), 0);
      ann.z_order = ReadUnsignedOrDefault<std::uint64_t>(
          ao.value(QStringLiteral("z_order")), 1);
      ann.font_family =
          FromQStr(ao.value(QStringLiteral("font_family")).toString());
      ann.font_size = ao.value(QStringLiteral("font_size")).toInt(10);
      ann.rich_text_html =
          ao.value(QStringLiteral("rich_text_html")).toBool(false);
      ann.tex_enabled = ao.value(QStringLiteral("tex_enabled")).toBool(false);
      ann.link_url = FromQStr(ao.value(QStringLiteral("link_url")).toString());
      for (const auto& acv :
           ao.value(QStringLiteral("connectors")).toArray()) {
        const QJsonObject aco = acv.toObject();
        AnnotationConnector ac;
        if (!acv.isObject() ||
            !ReadBoundedUnsigned<localroute::Id>(
                aco.value(QStringLiteral("id")), 0, &ac.id) ||
            !ReadBoundedUnsigned<localroute::Id>(
                aco.value(QStringLiteral("target_block_id")), 0,
                &ac.target_block_id) ||
            !ReadBoundedUnsigned<localroute::Id>(
                aco.value(QStringLiteral("target_area_id")), 0,
                &ac.target_area_id)) {
          if (error) *error = "invalid annotation link";
          return false;
        }
        ac.fallback_point = {aco.value(QStringLiteral("fx")).toDouble(),
                             aco.value(QStringLiteral("fy")).toDouble()};
        ann.connectors.push_back(ac);
      }
      page.model.annotations().push_back(std::move(ann));
    }

    for (const auto& dv :
         po.value(QStringLiteral("dangling_signals")).toArray()) {
      if (!dv.isObject()) {
        if (error) *error = "invalid dangling signal entry";
        return false;
      }
      const QJsonObject d_o = dv.toObject();
      if (!CheckArrays(d_o, {QStringLiteral("points")}, error)) return false;
      if (!CheckSignalCollections(d_o, error)) return false;
      CanvasDanglingSignal d;
      if (!ReadBoundedUnsigned<localroute::Id>(d_o.value(QStringLiteral("id")),
                                               0, &d.id)) {
        if (error) *error = "invalid dangling signal id";
        return false;
      }
      d.attached_block_id = ReadUnsignedOrDefault<localroute::Id>(
          d_o.value(QStringLiteral("attached_block_id")), 0);
      d.attached_pin_id = ReadUnsignedOrDefault<localroute::Id>(
          d_o.value(QStringLiteral("attached_pin_id")), 0);
      if (legacy_zero != 0 && d.attached_pin_id != 0 &&
          d_o.value(QStringLiteral("attached_block_id")).toDouble(-1.0) ==
              0.0) {
        d.attached_block_id = legacy_zero;
      }
      d.z_order = ReadUnsignedOrDefault<std::uint64_t>(
          d_o.value(QStringLiteral("z_order")), 1);
      d.attached_at_start =
          d_o.value(QStringLiteral("attached_at_start")).toBool(true);
      d.is_output_free_end =
          d_o.value(QStringLiteral("is_output_free_end")).toBool(true);
      d.is_branch_anchor =
          d_o.value(QStringLiteral("is_branch_anchor")).toBool(false);
      d.points = PointsFromJson(d_o.value(QStringLiteral("points")).toArray());
      d.visual =
          SignalVisualFromJson(d_o.value(QStringLiteral("visual")).toObject());
      page.model.AddDanglingSignal(std::move(d));
    }

    page.model.RestoreZOrder();
    proj.pages.push_back(std::move(page));
  }

  for (const auto& vmv :
       root.value(QStringLiteral("model_viewmarks")).toArray()) {
    if (!vmv.isObject()) {
      if (error) *error = "invalid viewmark entry";
      return false;
    }
    const auto mark = vmv.toObject();
    if (!CheckArrays(mark, {QStringLiteral("navigation_stack")}, error))
      return false;
    Viewmark vm = ViewmarkFromJson(mark);
    bool valid = page_ids.count(vm.page_id) != 0;
    for (localroute::Id pid : vm.navigation_stack) {
      if (page_ids.count(pid) == 0) {
        valid = false;
        break;
      }
    }
    if (!valid) {
      vm.dimmed = true;
    }
    proj.model_viewmarks.push_back(std::move(vm));
  }

  if (!CheckProjectIds(proj, error)) return false;
  *out = std::move(proj);
  return true;
}

QByteArray ModelSerializer::SerializeToBytes(const SerializedProject& project) {
  return QJsonDocument(ToJson(project)).toJson(QJsonDocument::Indented);
}

bool ModelSerializer::DeserializeFromBytes(const QByteArray& bytes,
                                           SerializedProject* out,
                                           std::string* error) {
  if (bytes.size() > kMaxProjectFileBytes) {
    if (error) *error = "project file exceeds 64 MiB limit";
    return false;
  }
  QJsonParseError parse_err;
  const QJsonDocument doc = QJsonDocument::fromJson(bytes, &parse_err);
  if (parse_err.error != QJsonParseError::NoError || !doc.isObject()) {
    if (error) *error = "invalid json";
    return false;
  }
  return FromJson(doc.object(), out, error);
}

bool ModelSerializer::SaveToFile(const QString& path,
                                 const SerializedProject& project,
                                 std::string* error,
                                 ProjectSaveFailure* failure) {
  if (failure) *failure = ProjectSaveFailure::kInvalidProject;
  if (!CheckProjectIds(project, error)) return false;
  const QByteArray bytes = SerializeToBytes(project);
  // Check the exact payload, before opening (or replacing) the destination.
  if (bytes.size() > kMaxProjectFileBytes) {
    if (error)
      *error =
          "project exceeds 64 MiB; reduce or split the project before saving";
    return false;
  }
  constexpr int kSaveAttempts = 5;
  for (int attempt = 0; attempt < kSaveAttempts; ++attempt) {
    if (attempt > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    auto* detail = attempt + 1 == kSaveAttempts ? error : nullptr;
    if (internal::WriteAtomicFile(path, bytes, detail)) {
      if (failure) *failure = ProjectSaveFailure::kNone;
      return true;
    }
  }
  if (failure) *failure = ProjectSaveFailure::kDestination;
  return false;
}

bool ModelSerializer::LoadFromFile(const QString& path, SerializedProject* out,
                                   std::string* error) {
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly)) {
    if (error) *error = "failed to open file";
    return false;
  }
  if (f.size() > kMaxProjectFileBytes) {
    if (error) *error = "project file exceeds 64 MiB limit";
    return false;
  }
  return DeserializeFromBytes(f.read(kMaxProjectFileBytes + 1), out, error);
}

}  // namespace canvas::core
