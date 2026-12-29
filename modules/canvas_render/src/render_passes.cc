// Implements ResolveDomainColor, zoom-adaptive metrics, and branch
// highlighters.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#include "canvas/render/render_passes.h"

#include <QColor>
#include <QFontDatabase>
#include <QFontMetricsF>
#include <QLinearGradient>
#include <QPen>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "canvas/core/canvas_geometry_core.h"

namespace canvas::render {

namespace {

inline QColor Rgba(std::uint32_t rgba) {
  return QColor::fromRgba(static_cast<QRgb>(rgba));
}

}  // namespace

QColor ResolveDomainColor(core::PhysicalDomain domain, bool enabled,
                          const core::ThemeConfig& theme,
                          const QColor& fallback) {
  if (!enabled) {
    return fallback;
  }
  switch (domain) {
    case core::PhysicalDomain::kElectrical:
      return Rgba(theme.domain_electrical);
    case core::PhysicalDomain::kMechanical:
      return Rgba(theme.domain_mechanical);
    case core::PhysicalDomain::kThermal:
      return Rgba(theme.domain_thermal);
    case core::PhysicalDomain::kTwoPhase:
      return Rgba(theme.domain_two_phase);
    case core::PhysicalDomain::kNone:
      return fallback;
  }
  return fallback;
}

QColor ResolveDomainColor(core::PhysicalDomain domain, bool enabled,
                          const core::ThemeConfig& theme) {
  return ResolveDomainColor(domain, enabled, theme, Rgba(theme.block_border));
}

QFont MakeCanvasFont(const QString& family, double point_size_f, int weight) {
  QString chosen = family.trimmed();
  if (chosen.isEmpty()) {
    static const QString kPreferredSans = []() {
      const QFontDatabase db;
      const QStringList candidates = {
          QStringLiteral("Arial"),
          QStringLiteral("Helvetica"),
          QStringLiteral("Segoe UI"),
      };
      for (const QString& cand : candidates) {
        if (db.hasFamily(cand)) {
          return cand;
        }
      }
      return QStringLiteral("Arial");
    }();
    chosen = kPreferredSans;
  }
  QFont font(chosen);
  font.setStyleHint(QFont::SansSerif, QFont::PreferAntialias);
  font.setPointSizeF(std::max(1.0, point_size_f));
  font.setWeight(weight);
  font.setHintingPreference(QFont::PreferNoHinting);
  font.setKerning(true);
  font.setStyleStrategy(QFont::PreferAntialias);
  return font;
}

double ComputeBlockBorderScreenWidthPx(double zoom, double base_px) {
  const double z = std::max(zoom, 0.05);
  const double base = (base_px > 0.0) ? base_px : 1.0;
  const double t = std::clamp((z - 1.0) / 9.0, 0.0, 1.0);
  const double factor =
      1.0 +
      3.0 * t;  // 100% -> 1.0px, 400% -> 2.0px, 700% -> 3.0px, 1000% -> 4.0px
  return std::clamp(base * factor, 1.0, 4.0);
}

// 统一单源缩放公式：低缩放（< 1.0）连续淡化至 0.15，避免缩略图过黑成团。
double ComputeBlockBorderOpacityFactor(double zoom) {
  if (zoom >= 1.0) {
    return 1.0;
  }
  const double z = std::clamp(zoom, 0.05, 1.0);
  return 0.15 + 0.85 * z;
}

QColor ApplyBlockBorderZoomFade(const QColor& border_color, double zoom) {
  const double factor = ComputeBlockBorderOpacityFactor(zoom);
  if (factor >= 1.0 - 1e-9) {
    return border_color;
  }
  QColor faded = border_color;
  faded.setAlpha(std::clamp(
      static_cast<int>(std::lround(border_color.alpha() * factor)), 0, 255));
  return faded;
}

// 选框轮廓从 100% 的 3.0 px 连续增至 1000% 的 7.5 px，与黑色边框零白缝贴合。
double ComputeBlockSelectionOutlineWidthPx(double zoom) {
  const double z = std::max(zoom, 0.05);
  const double t = std::clamp((z - 1.0) / 9.0, 0.0, 1.0);
  return 3.0 + 4.5 * t;  // 100% -> 3.0px, 400% -> 4.5px, 1000% -> 7.5px
}

QBrush MakeSubsystemFillBrush(const QRectF& target_rect) {
  QLinearGradient grad(target_rect.topLeft(), target_rect.bottomLeft());
  grad.setColorAt(0.0, QColor(255, 255, 255));
  grad.setColorAt(0.45, QColor(250, 251, 252));
  grad.setColorAt(1.0, QColor(220, 223, 228));
  return QBrush(grad);
}

double ComputeBlockSelectionGlowWidthPx(double zoom) {
  return ComputeBlockSelectionOutlineWidthPx(zoom) + 2.0;
}

double ComputeBlockSelectionOutsetPx(double zoom, double border_base_px) {
  const double border_w = ComputeBlockBorderScreenWidthPx(zoom, border_base_px);
  const double outline_w = ComputeBlockSelectionOutlineWidthPx(zoom);
  return 0.5 * border_w + 0.5 * outline_w;
}

double ComputeMultiBoxOutsetPx(double zoom, double base_outset_px,
                               double border_base_px) {
  const double sel_outset = ComputeBlockSelectionOutsetPx(zoom, border_base_px);
  const double sel_outline_w = ComputeBlockSelectionOutlineWidthPx(zoom);
  return std::max(base_outset_px, sel_outset + 0.5 * sel_outline_w + 4.0);
}

AdaptiveArrowGeometry ComputeAdaptiveArrowGeometry(double base_arrow_len,
                                                   double base_arrow_half_w,
                                                   double tip_inset_px,
                                                   double zoom, double stub_len,
                                                   bool is_highlighted) {
  AdaptiveArrowGeometry g;
  const double safe_zoom = std::max(zoom, 0.05);
  const double inv_zoom = 1.0 / safe_zoom;
  const double eff_tip_px =
      is_highlighted ? 0.0 : std::min(tip_inset_px, 1.2 * safe_zoom);
  g.tip_inset_px = eff_tip_px;
  g.tip_inset_world = eff_tip_px * inv_zoom;
  if (stub_len < base_arrow_len + g.tip_inset_world) {
    const double min_floor =
        std::min(4.0, std::max(0.5, stub_len - g.tip_inset_world - 0.5));
    g.eff_len =
        std::min(base_arrow_len,
                 std::max(min_floor, stub_len - g.tip_inset_world - 1.0));
  } else {
    g.eff_len = base_arrow_len;
  }
  const double scale =
      base_arrow_len > 1e-6 ? (g.eff_len / base_arrow_len) : 1.0;
  g.eff_half_w = base_arrow_half_w * scale;
  g.wire_trim =
      is_highlighted ? g.eff_len : (g.tip_inset_world + 0.5 * g.eff_len);
  if (stub_len > 1e-6) {
    g.wire_trim = std::min(g.wire_trim, std::max(0.0, stub_len - 0.5));
  }
  return g;
}

bool TrimHighlightedRouteAgainstUnselected(
    const std::vector<localroute::Point>& pts,
    const std::vector<const std::vector<localroute::Point>*>& unselected_sibs,
    std::vector<localroute::Point>* out_trimmed) {
  if (!out_trimmed || pts.size() < 2 || unselected_sibs.empty()) {
    return false;
  }
  std::vector<double> cum_len(pts.size(), 0.0);
  for (std::size_t i = 1; i < pts.size(); ++i) {
    cum_len[i] = cum_len[i - 1] +
                 std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
  }
  const double total_len = cum_len.back();
  if (total_len <= 1e-4) {
    return false;
  }
  std::vector<std::pair<double, double>> intervals;
  for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
    const localroute::Point& a = pts[i];
    const localroute::Point& b = pts[i + 1];
    const double seg_len = cum_len[i + 1] - cum_len[i];
    if (seg_len <= 1e-6) continue;
    const bool a_h = std::abs(a.y - b.y) <= 1e-3;
    const bool a_v = std::abs(a.x - b.x) <= 1e-3;
    if (!a_h && !a_v) continue;
    for (const auto* sib_pts : unselected_sibs) {
      for (std::size_t j = 0; j + 1 < sib_pts->size(); ++j) {
        const localroute::Point& c = (*sib_pts)[j];
        const localroute::Point& d = (*sib_pts)[j + 1];
        if (a_h && std::abs(c.y - d.y) <= 1e-3 && std::abs(a.y - c.y) <= 1e-2) {
          const double lo = std::max(std::min(a.x, b.x), std::min(c.x, d.x));
          const double hi = std::min(std::max(a.x, b.x), std::max(c.x, d.x));
          if (hi > lo + 1e-4) {
            const double s0 = cum_len[i] + std::abs(lo - a.x);
            const double s1 = cum_len[i] + std::abs(hi - a.x);
            intervals.emplace_back(std::min(s0, s1), std::max(s0, s1));
          }
        } else if (a_v && std::abs(c.x - d.x) <= 1e-3 &&
                   std::abs(a.x - c.x) <= 1e-2) {
          const double lo = std::max(std::min(a.y, b.y), std::min(c.y, d.y));
          const double hi = std::min(std::max(a.y, b.y), std::max(c.y, d.y));
          if (hi > lo + 1e-4) {
            const double s0 = cum_len[i] + std::abs(lo - a.y);
            const double s1 = cum_len[i] + std::abs(hi - a.y);
            intervals.emplace_back(std::min(s0, s1), std::max(s0, s1));
          }
        }
      }
    }
  }
  if (intervals.empty()) {
    return false;
  }
  std::sort(intervals.begin(), intervals.end());
  double s_cut = 0.0;
  if (intervals.front().first <= 1e-2) {
    s_cut = intervals.front().second;
    for (std::size_t k = 1; k < intervals.size(); ++k) {
      if (intervals[k].first <= s_cut + 1e-2) {
        s_cut = std::max(s_cut, intervals[k].second);
      } else {
        break;
      }
    }
  }
  if (s_cut <= 1e-3 || s_cut >= total_len - 1e-3) {
    return false;
  }
  out_trimmed->clear();
  for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
    if (cum_len[i + 1] <= s_cut + 1e-6) continue;
    if (out_trimmed->empty()) {
      if (cum_len[i] < s_cut - 1e-6) {
        const double seg_len = cum_len[i + 1] - cum_len[i];
        const double t = (s_cut - cum_len[i]) / std::max(1e-9, seg_len);
        out_trimmed->push_back({pts[i].x + (pts[i + 1].x - pts[i].x) * t,
                                pts[i].y + (pts[i + 1].y - pts[i].y) * t});
      } else {
        out_trimmed->push_back(pts[i]);
      }
    }
    out_trimmed->push_back(pts[i + 1]);
  }
  return out_trimmed->size() >= 2;
}

// 分支网父干线高亮裁剪：仅当单选单一分支网或首选参考落在该网时加粗干线；
// 仅选中下游子线时从最后分叉处裁剪父段，避免未选中的共享干线被误染蓝。
HighlightedBranchPlan BuildHighlightedBranchPlan(
    const std::vector<localroute::Id>& routed_hi_cids,
    const std::unordered_map<localroute::Id, localroute::Conn>& all_conns,
    const std::unordered_map<localroute::Id, localroute::Route>& routes,
    const std::unordered_map<localroute::Id, std::uint64_t>& conn_net_ids,
    bool no_other_sel, bool all_selected_single_net, bool is_multi_selection,
    localroute::Id reference_conn_id) {
  HighlightedBranchPlan plan;
  if (routed_hi_cids.empty()) {
    return plan;
  }
  struct BranchNetKey {
    bool is_custom = false;
    std::uint64_t key = 0;
    bool operator==(const BranchNetKey& o) const {
      return is_custom == o.is_custom && key == o.key;
    }
  };
  struct BranchNetKeyHash {
    std::size_t operator()(const BranchNetKey& k) const noexcept {
      const std::size_t h = std::hash<std::uint64_t>{}(k.key);
      return k.is_custom ? (h ^ 0x9e3779b97f4a7c15ULL) : h;
    }
  };
  auto net_key_of_id = [&](localroute::Id cid) -> BranchNetKey {
    const auto nit = conn_net_ids.find(cid);
    if (nit != conn_net_ids.end()) {
      return {true, nit->second};
    }
    const auto cit = all_conns.find(cid);
    if (cit != all_conns.end()) {
      return {false, (static_cast<std::uint64_t>(cit->second.src) << 32) |
                         static_cast<std::uint64_t>(cit->second.sp)};
    }
    return {false, static_cast<std::uint64_t>(cid)};
  };

  std::unordered_set<localroute::Id> hi_set(routed_hi_cids.begin(),
                                            routed_hi_cids.end());
  std::unordered_set<BranchNetKey, BranchNetKeyHash> hi_net_keys;
  for (localroute::Id cid : routed_hi_cids) {
    hi_net_keys.insert(net_key_of_id(cid));
  }

  std::unordered_map<BranchNetKey,
                     std::vector<const std::vector<localroute::Point>*>,
                     BranchNetKeyHash>
      unselected_by_net;
  for (const auto& ckv : all_conns) {
    if (hi_set.count(ckv.first)) continue;
    const BranchNetKey nk = net_key_of_id(ckv.first);
    if (!hi_net_keys.count(nk)) continue;
    const auto rit = routes.find(ckv.first);
    if (rit != routes.end() && rit->second.points.size() >= 2 &&
        rit->second.status != localroute::Status::kPending) {
      unselected_by_net[nk].push_back(&rit->second.points);
    }
  }

  std::vector<std::pair<BranchNetKey, std::vector<localroute::Id>>>
      hi_routed_by_net;
  std::unordered_map<BranchNetKey, std::size_t, BranchNetKeyHash> hi_net_slot;
  for (localroute::Id cid : routed_hi_cids) {
    const auto rit = routes.find(cid);
    if (rit == routes.end() || rit->second.points.size() < 2) continue;
    const BranchNetKey nk = net_key_of_id(cid);
    if (!unselected_by_net.empty()) {
      const auto uit = unselected_by_net.find(nk);
      if (uit != unselected_by_net.end()) {
        std::vector<localroute::Point> trimmed;
        if (TrimHighlightedRouteAgainstUnselected(rit->second.points,
                                                  uit->second, &trimmed)) {
          plan.trimmed_routes.emplace(cid, std::move(trimmed));
        }
      }
    }
    const auto sit = hi_net_slot.find(nk);
    if (sit == hi_net_slot.end()) {
      hi_net_slot.emplace(nk, hi_routed_by_net.size());
      hi_routed_by_net.push_back({nk, {cid}});
    } else {
      hi_routed_by_net[sit->second].second.push_back(cid);
    }
  }

  auto effective_hi_pts =
      [&](localroute::Id cid) -> const std::vector<localroute::Point>* {
    const auto tit = plan.trimmed_routes.find(cid);
    if (tit != plan.trimmed_routes.end() && tit->second.size() >= 2) {
      return &tit->second;
    }
    const auto rit = routes.find(cid);
    if (rit != routes.end() && rit->second.points.size() >= 2) {
      return &rit->second.points;
    }
    return nullptr;
  };

  const bool has_ref_conn = (reference_conn_id != 0);
  const BranchNetKey ref_net =
      has_ref_conn ? net_key_of_id(reference_conn_id) : BranchNetKey{};
  const bool only_this_branch_net = no_other_sel && all_selected_single_net;

  for (auto& net_group : hi_routed_by_net) {
    auto& net_cids = net_group.second;
    std::sort(net_cids.begin(), net_cids.end());
    if (net_cids.size() >= 2) {
      const auto* pts0 = effective_hi_pts(net_cids.front());
      double s_split = pts0 ? std::numeric_limits<double>::max() : 0.0;
      if (pts0) {
        for (std::size_t idx = 1; idx < net_cids.size(); ++idx) {
          const auto* ptsi = effective_hi_pts(net_cids[idx]);
          if (!ptsi) {
            s_split = 0.0;
            break;
          }
          s_split =
              std::min(s_split, core::ComputeCommonPrefixLength(*pts0, *ptsi));
          if (s_split <= 1e-2) break;
        }
      }
      if (pts0 && s_split > 1e-2 &&
          s_split < std::numeric_limits<double>::max()) {
        std::vector<localroute::Point> parent_prefix;
        core::SplitPolylineAtArcLength(*pts0, s_split, &parent_prefix, nullptr);
        if (parent_prefix.size() >= 2) {
          const bool ref_in_this_net =
              has_ref_conn && ref_net == net_group.first;
          const bool emphasize_parent_trunk =
              only_this_branch_net || ref_in_this_net;
          plan.entries.push_back({net_cids.front(), std::move(parent_prefix),
                                  emphasize_parent_trunk, true, false, false,
                                  false});
        }
        for (localroute::Id cid : net_cids) {
          const auto* eff = effective_hi_pts(cid);
          if (!eff) continue;
          std::vector<localroute::Point> child_suffix;
          core::SplitPolylineAtArcLength(*eff, s_split, nullptr, &child_suffix);
          if (child_suffix.size() >= 2) {
            plan.entries.push_back({cid, std::move(child_suffix), false, false,
                                    true, plan.trimmed_routes.count(cid) != 0,
                                    true});
          }
        }
        continue;
      }
    }
    for (localroute::Id cid : net_cids) {
      const auto* eff = effective_hi_pts(cid);
      if (!eff) continue;
      const bool is_ref = is_multi_selection && has_ref_conn &&
                          reference_conn_id == cid &&
                          !(no_other_sel && all_selected_single_net);
      plan.entries.push_back({cid, *eff, is_ref, false, true,
                              plan.trimmed_routes.count(cid) != 0, false});
    }
  }
  return plan;
}

double ComputeSoftShadowScale(double zoom) {
  const double z = std::max(zoom, 0.05);
  if (z <= 1.0) {
    return 0.6 + 0.4 * z;
  }
  const double t = std::clamp((z - 1.0) / 9.0, 0.0, 1.0);
  return 1.0 + 1.5 * t;
}

bool IsAxisAlignedRectBlockShape(core::BlockShape shape) {
  switch (shape) {
    case core::BlockShape::kStandardRect:
    case core::BlockShape::kSumRect:
    case core::BlockShape::kSubsystem:
    case core::BlockShape::kModelReference:
    case core::BlockShape::kGoto:
    case core::BlockShape::kFrom:
      return true;
    case core::BlockShape::kPill:
    case core::BlockShape::kGainTriangle:
    case core::BlockShape::kSumCircle:
    case core::BlockShape::kNarrowBar:
    case core::BlockShape::kBusbar:
    case core::BlockShape::kInBusElement:
    case core::BlockShape::kOutBusElement:
      return false;
  }
  return false;
}

// 在屏幕像素网格上对齐矩形外框，消除非整数缩放下的灰边与选中框 1 px 白缝。
SnappedBlockFrame ComputeSnappedBlockFrame(const QRectF& screen_rect,
                                           double zoom, double border_base_px) {
  const QRectF norm = screen_rect.normalized();
  const double l = std::round(norm.left());
  const double t = std::round(norm.top());
  const double r = std::max(l + 1.0, std::round(norm.right()));
  const double b = std::max(t + 1.0, std::round(norm.bottom()));
  const QRectF snapped(l, t, r - l, b - t);
  const int bw_px =
      std::max(1, static_cast<int>(std::lround(
                      ComputeBlockBorderScreenWidthPx(zoom, border_base_px))));
  const double out_px = static_cast<double>(bw_px / 2);
  const double in_px = static_cast<double>(bw_px - bw_px / 2);
  const QRectF outer = snapped.adjusted(-out_px, -out_px, out_px, out_px);
  const double il = l + in_px;
  const double it = t + in_px;
  const double ir = std::max(il, r - in_px);
  const double ib = std::max(it, b - in_px);
  return {snapped, outer, QRectF(il, it, ir - il, ib - it)};
}

void DrawSnappedRectBlockBorder(QPainter& painter, const QRectF& screen_rect,
                                double zoom, double border_base_px,
                                const QBrush& fill_brush,
                                const QColor& left_border_color,
                                const QColor& right_border_color) {
  const SnappedBlockFrame f =
      ComputeSnappedBlockFrame(screen_rect, zoom, border_base_px);
  painter.save();
  painter.resetTransform();
  painter.setRenderHint(QPainter::Antialiasing, false);
  painter.setPen(Qt::NoPen);
  if (left_border_color == right_border_color) {
    painter.fillRect(f.border_outer, left_border_color);
  } else {
    const double mid_x = std::round(f.snapped_rect.center().x());
    const QRectF left_r(f.border_outer.left(), f.border_outer.top(),
                        std::max(0.0, mid_x - f.border_outer.left()),
                        f.border_outer.height());
    const QRectF right_r(mid_x, f.border_outer.top(),
                         std::max(0.0, f.border_outer.right() - mid_x),
                         f.border_outer.height());
    painter.fillRect(left_r, left_border_color);
    painter.fillRect(right_r, right_border_color);
  }
  if (f.border_inner.width() > 0.0 && f.border_inner.height() > 0.0) {
    painter.fillRect(f.border_inner, fill_brush);
  }
  painter.restore();
}

void DrawBlockSelectionFrame(QPainter& painter, const QRectF& screen_rect,
                             double zoom, double border_base_px,
                             const QColor& outline_color,
                             const QColor& glow_color, bool draw_glow) {
  const SnappedBlockFrame f =
      ComputeSnappedBlockFrame(screen_rect, zoom, border_base_px);
  const double ow = std::round(ComputeBlockSelectionOutlineWidthPx(zoom));
  const QRectF oo = f.border_outer.adjusted(-ow, -ow, ow, ow);
  painter.save();
  painter.resetTransform();
  painter.setRenderHint(QPainter::Antialiasing, false);
  painter.setPen(Qt::NoPen);
  if (draw_glow) {
    constexpr double kGlowPad = 2.0;
    const QRectF go = oo.adjusted(-kGlowPad, -kGlowPad, kGlowPad, kGlowPad);
    painter.fillRect(QRectF(go.left(), go.top(), go.width(), kGlowPad),
                     glow_color);
    painter.fillRect(QRectF(go.left(), oo.bottom(), go.width(), kGlowPad),
                     glow_color);
    painter.fillRect(QRectF(go.left(), oo.top(), kGlowPad, oo.height()),
                     glow_color);
    painter.fillRect(QRectF(oo.right(), oo.top(), kGlowPad, oo.height()),
                     glow_color);
  }
  painter.fillRect(QRectF(oo.left(), oo.top(), oo.width(), ow), outline_color);
  painter.fillRect(QRectF(oo.left(), f.border_outer.bottom(), oo.width(), ow),
                   outline_color);
  painter.fillRect(
      QRectF(oo.left(), f.border_outer.top(), ow, f.border_outer.height()),
      outline_color);
  painter.fillRect(QRectF(f.border_outer.right(), f.border_outer.top(), ow,
                          f.border_outer.height()),
                   outline_color);
  painter.restore();
}

int ComputeSelectedWireHaloWidthPx(double zoom, bool is_reference) {
  if (is_reference) return 9;
  return (zoom < 3.0) ? 5 : 7;
}

int ComputeTraceWireHaloWidthPx(double zoom, bool active_candidate) {
  const int base = (zoom < 3.0) ? 5 : ((zoom < 6.0) ? 7 : 9);
  return active_candidate ? (base + 2) : base;
}

double ComputeSelectedArrowHaloWidthPx(double zoom, bool is_reference) {
  const double z = std::max(zoom, 0.35);
  const double wire_side_px =
      static_cast<double>(ComputeSelectedWireHaloWidthPx(z, is_reference) - 1) *
      0.5;
  const double zoom_scaled_outer_px =
      is_reference ? std::clamp(2.2 + 1.8 * std::sqrt(z), 4.0, 9.5)
                   : std::clamp(0.4 + 1.8 * std::sqrt(z), 2.0, 8.0);
  const double outer_px = std::max(wire_side_px, zoom_scaled_outer_px);
  return 2.0 * outer_px;
}

double ComputePhysicalWireScreenWidthPx(double zoom, double base_world_px) {
  const double z = std::max(zoom, 0.05);
  const double base = (base_world_px > 0.0) ? base_world_px : 1.4;
  return std::max(1.0, base * z);
}

double ComputeSelectedPhysicalWireHaloWidthPx(double zoom, bool is_reference,
                                              double base_world_px) {
  const double core_w = ComputePhysicalWireScreenWidthPx(zoom, base_world_px);
  const double base_wire_halo =
      static_cast<double>(ComputeSelectedWireHaloWidthPx(zoom, is_reference));
  const double side_margin =
      std::max((base_wire_halo - 1.0) * 0.5,
               (is_reference ? 2.6 : 1.6) * std::sqrt(std::max(zoom, 0.35)));
  return std::max(base_wire_halo, core_w + 2.0 * side_margin);
}

QPen MakeSelectedWireHaloPen(const QColor& color, double zoom,
                             bool is_reference) {
  QPen pen(
      color,
      static_cast<double>(ComputeSelectedWireHaloWidthPx(zoom, is_reference)),
      Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
  pen.setCosmetic(true);
  return pen;
}

QPen MakeSelectedArrowHaloPen(const QColor& color, double zoom,
                              bool is_reference) {
  QPen pen(color, ComputeSelectedArrowHaloWidthPx(zoom, is_reference),
           Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
  pen.setCosmetic(true);
  return pen;
}

QString FormatBlockFaceParameter(const core::CanvasBlockState& visual,
                                 const QFont& font, double available_width) {
  const QString raw =
      QString::fromUtf8(visual.main_parameter.data(),
                        static_cast<int>(visual.main_parameter.size()));
  if (raw.isEmpty()) {
    return raw;
  }
  const QFontMetricsF fm(font);
  if (available_width <= 4.0 || fm.horizontalAdvance(raw) > available_width) {
    if (!visual.overflow_placeholder.empty()) {
      return QString::fromUtf8(
          visual.overflow_placeholder.data(),
          static_cast<int>(visual.overflow_placeholder.size()));
    }
    return fm.elidedText(raw, Qt::ElideRight, std::max(4.0, available_width));
  }
  return raw;
}

}  // namespace canvas::render
