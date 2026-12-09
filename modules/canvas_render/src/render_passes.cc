#include "canvas/render/render_passes.h"

#include <QFontDatabase>
#include <QFontMetricsF>
#include <QLinearGradient>
#include <QPainterPath>
#include <QPen>
#include <QPolygonF>
#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "canvas/core/canvas_geometry_core.h"
#include "canvas/render/block_symbol_painter.h"
#include "canvas/render/tunnel_crossing_math.h"

namespace canvas::render {
namespace {

QColor Rgba(std::uint32_t rgba) {
  return QColor::fromRgba(static_cast<QRgb>(rgba));
}

QColor DomainColor(core::PhysicalDomain domain, bool enabled,
                   const core::ThemeConfig& theme) {
  if (!enabled) {
    return Rgba(theme.block_border);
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
      return Rgba(theme.block_border);
  }
  return Rgba(theme.block_border);
}

void ApplyCameraTransform(QPainter& painter, const ViewportCamera& camera) {
  painter.translate(camera.pan_x(), camera.pan_y());
  painter.scale(camera.zoom(), camera.zoom());
}

struct OrthoSeg {
  localroute::Id conn_id = 0;
  std::uint64_t net = 0;
  double fixed = 0.0;
  double start = 0.0;
  double end = 0.0;
  QColor color;
  double width = 1.0;
  bool selected = false;
  bool is_ref = false;
  std::uint8_t flat_caps = 0;
  bool is_physical = false;
};

void DrawBlockShapeOutline(QPainter& painter, core::BlockShape shape,
                           const QRectF& r,
                           const core::CanvasBlockState* visual = nullptr,
                           bool shadow_only = false) {
  auto draw_unrotated = [&](const QRectF& lr) {
    switch (shape) {
      case core::BlockShape::kPill: {
        const double rad = std::min(lr.width(), lr.height()) * 0.48;
        painter.drawRoundedRect(lr, rad, rad);
        break;
      }
      case core::BlockShape::kGainTriangle: {
        const QPolygonF tri({QPointF(lr.left(), lr.top()),
                             QPointF(lr.right(), lr.center().y()),
                             QPointF(lr.left(), lr.bottom())});
        painter.drawPolygon(tri);
        break;
      }
      case core::BlockShape::kSumCircle: {
        const double d = std::min(lr.width(), lr.height());
        painter.drawEllipse(QRectF(lr.center().x() - d * 0.5,
                                   lr.center().y() - d * 0.5, d, d));
        break;
      }
      case core::BlockShape::kSubsystem:
      case core::BlockShape::kModelReference: {
        painter.drawRect(lr);
        if (!shadow_only && lr.width() > 14.0 && lr.height() > 14.0) {
          painter.drawRect(lr.adjusted(4.0, 4.0, -4.0, -4.0));
        }
        break;
      }
      case core::BlockShape::kInBusElement:
      case core::BlockShape::kOutBusElement:
      case core::BlockShape::kGoto:
      case core::BlockShape::kFrom:
      case core::BlockShape::kNarrowBar:
      case core::BlockShape::kBusbar:
      case core::BlockShape::kSumRect:
      case core::BlockShape::kStandardRect:
        painter.drawRect(lr);
        break;
    }
  };
  if (shape == core::BlockShape::kBusbar || !visual) {
    draw_unrotated(r);
    return;
  }
  const int turns = (visual->quarter_turns % 4 + 4) % 4;
  const bool flipped = visual->flipped;
  if (turns == 0 && !flipped) {
    draw_unrotated(r);
    return;
  }
  painter.save();
  painter.translate(r.center());
  painter.rotate(turns * 90.0);
  if (flipped) {
    painter.scale(-1.0, 1.0);
  }
  const bool odd_turn = (turns % 2) != 0;
  const double local_w = odd_turn ? r.height() : r.width();
  const double local_h = odd_turn ? r.width() : r.height();
  draw_unrotated(QRectF(-local_w * 0.5, -local_h * 0.5, local_w, local_h));
  painter.restore();
}

}  // namespace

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
  const double factor = 1.0 + 3.0 * t;  // 100% -> 1.0px, 400% -> 2.0px, 700% -> 3.0px, 1000% -> 4.0px
  return std::clamp(base * factor, 1.0, 4.0);
}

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

double ComputeBlockSelectionOutlineWidthPx(double zoom) {
  const double z = std::max(zoom, 0.05);
  const double t = std::clamp((z - 1.0) / 9.0, 0.0, 1.0);
  return 2.0 + 4.5 * t;  // 100% -> 2.0px, 400% -> 3.5px, 1000% -> 6.5px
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
    g.eff_len = std::min(
        base_arrow_len,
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
  auto net_key_of_id = [&](localroute::Id cid) -> std::uint64_t {
    const auto nit = conn_net_ids.find(cid);
    if (nit != conn_net_ids.end()) {
      return nit->second;
    }
    const auto cit = all_conns.find(cid);
    if (cit != all_conns.end()) {
      return (static_cast<std::uint64_t>(cit->second.src) << 32) |
             static_cast<std::uint64_t>(cit->second.sp);
    }
    return static_cast<std::uint64_t>(cid);
  };

  std::unordered_set<localroute::Id> hi_set(routed_hi_cids.begin(),
                                            routed_hi_cids.end());
  std::unordered_set<std::uint64_t> hi_net_keys;
  for (localroute::Id cid : routed_hi_cids) {
    hi_net_keys.insert(net_key_of_id(cid));
  }

  std::unordered_map<std::uint64_t,
                     std::vector<const std::vector<localroute::Point>*>>
      unselected_by_net;
  for (const auto& ckv : all_conns) {
    if (hi_set.count(ckv.first)) continue;
    const std::uint64_t nk = net_key_of_id(ckv.first);
    if (!hi_net_keys.count(nk)) continue;
    const auto rit = routes.find(ckv.first);
    if (rit != routes.end() && rit->second.points.size() >= 2 &&
        rit->second.status != localroute::Status::kPending) {
      unselected_by_net[nk].push_back(&rit->second.points);
    }
  }

  std::vector<std::pair<std::uint64_t, std::vector<localroute::Id>>>
      hi_routed_by_net;
  std::unordered_map<std::uint64_t, std::size_t> hi_net_slot;
  for (localroute::Id cid : routed_hi_cids) {
    const auto rit = routes.find(cid);
    if (rit == routes.end() || rit->second.points.size() < 2) continue;
    const std::uint64_t nk = net_key_of_id(cid);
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
  const std::uint64_t ref_net =
      has_ref_conn ? net_key_of_id(reference_conn_id) : 0;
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
          s_split = std::min(
              s_split, core::ComputeCommonPrefixLength(*pts0, *ptsi));
          if (s_split <= 1e-2) break;
        }
      }
      if (pts0 && s_split > 1e-2 &&
          s_split < std::numeric_limits<double>::max()) {
        std::vector<localroute::Point> parent_prefix;
        core::SplitPolylineAtArcLength(*pts0, s_split, &parent_prefix,
                                       nullptr);
        if (parent_prefix.size() >= 2) {
          const bool ref_in_this_net =
              has_ref_conn && ref_net == net_group.first;
          const bool emphasize_parent_trunk =
              only_this_branch_net || ref_in_this_net;
          plan.entries.push_back({net_cids.front(), std::move(parent_prefix),
                                  emphasize_parent_trunk, true, false, false});
        }
        for (localroute::Id cid : net_cids) {
          const auto* eff = effective_hi_pts(cid);
          if (!eff) continue;
          std::vector<localroute::Point> child_suffix;
          core::SplitPolylineAtArcLength(*eff, s_split, nullptr, &child_suffix);
          if (child_suffix.size() >= 2) {
            plan.entries.push_back(
                {cid, std::move(child_suffix), false, false, true,
                 plan.trimmed_routes.count(cid) != 0});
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
                              plan.trimmed_routes.count(cid) != 0});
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

SnappedBlockFrame ComputeSnappedBlockFrame(const QRectF& screen_rect,
                                           double zoom,
                                           double border_base_px) {
  const QRectF norm = screen_rect.normalized();
  const double l = std::round(norm.left());
  const double t = std::round(norm.top());
  const double r = std::max(l + 1.0, std::round(norm.right()));
  const double b = std::max(t + 1.0, std::round(norm.bottom()));
  const QRectF snapped(l, t, r - l, b - t);
  const double hb = 0.5 * ComputeBlockBorderScreenWidthPx(zoom, border_base_px);
  const QRectF outer = snapped.adjusted(-hb, -hb, hb, hb);
  const double il = l + hb;
  const double it = t + hb;
  const double ir = std::max(il, r - hb);
  const double ib = std::max(it, b - hb);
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
  const double ow = ComputeBlockSelectionOutlineWidthPx(zoom);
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
  painter.fillRect(QRectF(oo.left(), f.border_outer.top(), ow,
                          f.border_outer.height()),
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
  QPen pen(color,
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

void GridBackgroundPass::Render(QPainter& painter,
                                const RenderSceneSnapshot& scene,
                                RenderFrameScratch& /*scratch*/,
                                RenderCacheManager& /*cache*/) const {
  const QRectF bg_rect(0.0, 0.0, scene.camera.viewport_width(),
                       scene.camera.viewport_height());
  painter.fillRect(bg_rect, Rgba(scene.theme.canvas_background));
}

void AreaPass::Render(QPainter& painter, const RenderSceneSnapshot& scene,
                      RenderFrameScratch& /*scratch*/,
                      RenderCacheManager& /*cache*/) const {
  if (!scene.model || scene.model->annotations().empty()) {
    return;
  }
  ApplyCameraTransform(painter, scene.camera);
  const localroute::Rect vp = scene.camera.VisibleWorldRect();
  for (const core::CanvasAnnotation& ann : scene.model->annotations()) {
    if (ann.kind != core::CanvasAnnotationKind::kArea) {
      continue;
    }
    if (ann.rect.r < vp.l || ann.rect.l > vp.r || ann.rect.b < vp.t ||
        ann.rect.t > vp.b) {
      continue;
    }
    const QColor fill =
        ann.color != 0 ? Rgba(ann.color) : Rgba(scene.theme.area_fill);
    const QRectF r(ann.rect.l, ann.rect.t, ann.rect.r - ann.rect.l,
                   ann.rect.b - ann.rect.t);
    painter.setPen(QPen(fill.darker(118), 1.0));
    painter.setBrush(fill);
    painter.drawRect(r);

    const double bar_h = std::min(22.0, r.height() * 0.35);
    if (bar_h >= 8.0) {
      QColor header = fill.darker(108);
      header.setAlpha(220);
      painter.fillRect(QRectF(r.left(), r.top(), r.width(), bar_h), header);
    }
    if (!ann.text.empty() && scene.camera.zoom() >= 0.25) {
      painter.setPen(Rgba(scene.theme.block_border));
      painter.drawText(r.adjusted(8.0, 2.0, -8.0, -2.0),
                       Qt::AlignLeft | Qt::AlignTop,
                       QString::fromUtf8(ann.text.data(),
                                         static_cast<int>(ann.text.size())));
    }
  }
}

void SignalAndCrossingPass::Render(QPainter& painter,
                                   const RenderSceneSnapshot& scene,
                                   RenderFrameScratch& scratch,
                                   RenderCacheManager& /*cache*/) const {
  if (!scene.conns || !scene.routes || scene.routes->empty()) {
    return;
  }
  ApplyCameraTransform(painter, scene.camera);
  painter.setRenderHint(QPainter::Antialiasing, false);

  const std::unordered_map<localroute::Id, std::uint64_t> conn_net_ids =
      core::BuildConnectionNetIds(*scene.conns, scene.model);

  struct DiagSeg {
    QPointF a;
    QPointF b;
    QColor color;
    double width = 1.0;
    bool selected = false;
    bool is_ref = false;
    bool flat_end = false;
    bool is_physical = false;
  };
  struct SelectedArrow {
    localroute::Point tip;
    double ux = 1.0;
    double uy = 0.0;
    double stub_len = 0.0;
    double eff_len = 8.0;
    double eff_hw = 4.4;
    QColor core_col;
    bool is_ref = false;
  };
  std::vector<OrthoSeg> h_segs;
  std::vector<OrthoSeg> v_segs;
  std::vector<DiagSeg> diag_segs;
  std::vector<SelectedArrow> selected_arrows;
  h_segs.reserve(scene.routes->size() * 2);
  v_segs.reserve(scene.routes->size() * 2);

  const bool no_other_sel =
      !scene.selection ||
      (scene.selection->selected_blocks().empty() &&
       scene.selection->selected_dangling().empty() &&
       scene.selection->selected_areas().empty() &&
       scene.selection->selected_annotations().empty());
  bool all_selected_single_net = false;
  if (scene.selection && !scene.selection->selected_conns().empty()) {
    all_selected_single_net = true;
    bool has_net0 = false;
    std::uint64_t net0 = 0;
    for (localroute::Id scid : scene.selection->selected_conns()) {
      const auto nit = conn_net_ids.find(scid);
      const auto cit = scene.conns->find(scid);
      const std::uint64_t net =
          nit != conn_net_ids.end()
              ? nit->second
              : (cit != scene.conns->end()
                     ? ((static_cast<std::uint64_t>(cit->second.src) << 32) |
                        cit->second.sp)
                     : scid);
      if (!has_net0) {
        net0 = net;
        has_net0 = true;
      } else if (net != net0) {
        all_selected_single_net = false;
        break;
      }
    }
  }
  const bool multi_ref_conn =
      scene.selection && scene.selection->SelectionCount() >= 2 &&
      scene.selection->reference_kind() == core::ReferenceSelectionKind::kConn &&
      !(no_other_sel && all_selected_single_net);
  const localroute::Id ref_cid =
      multi_ref_conn ? scene.selection->reference_conn_id() : 0;

  const double arrow_len = scene.theme.input_arrow_length_px;
  const double arrow_hw = scene.theme.input_arrow_width_px * 0.5;
  const bool draw_arrows_in_pass = scene.camera.zoom() >= 0.35;

  auto emit_route_segs = [&](localroute::Id cid, std::uint64_t net,
                             const std::vector<localroute::Point>& pts,
                             const QColor& core_color, double core_width,
                             bool selected, bool is_ref, bool has_arrow,
                             bool is_physical) {
    std::size_t last_j = pts.size();
    double last_len = 0.0;
    double last_ux = 1.0;
    double last_uy = 0.0;
    if (has_arrow && draw_arrows_in_pass && pts.size() >= 2) {
      for (std::size_t k = pts.size() - 1; k > 0; --k) {
        const double dx = pts.back().x - pts[k - 1].x;
        const double dy = pts.back().y - pts[k - 1].y;
        const double len = std::hypot(dx, dy);
        if (len > 1e-6) {
          last_j = k;
          last_len = len;
          last_ux = dx / len;
          last_uy = dy / len;
          break;
        }
      }
    }
    const bool trim_last =
        has_arrow && draw_arrows_in_pass && last_j < pts.size() &&
        last_len > 1e-6;
    const AdaptiveArrowGeometry ag = ComputeAdaptiveArrowGeometry(
        arrow_len, arrow_hw, scene.theme.arrow_tip_inset_px,
        scene.camera.zoom(), last_len, selected);
    if (selected && trim_last) {
      selected_arrows.push_back({pts.back(), last_ux, last_uy, last_len,
                                 ag.eff_len, ag.eff_half_w, core_color,
                                 is_ref});
    }
    const double trim_len = trim_last ? ag.wire_trim : 0.0;
    for (std::size_t i = 1; i < pts.size(); ++i) {
      if (trim_last && i > last_j) {
        break;
      }
      const localroute::Point& a = pts[i - 1];
      localroute::Point b = pts[i];
      std::uint8_t flat_caps = 0;
      bool flat_end = false;
      if (trim_last && i == last_j) {
        if (last_len <= trim_len + 1e-6) {
          continue;
        }
        b = localroute::Point{pts.back().x - last_ux * trim_len,
                              pts.back().y - last_uy * trim_len};
        if (std::abs(a.y - b.y) <= 1e-6) {
          flat_caps = (last_ux > 0.0) ? 2 : 1;
        } else if (std::abs(a.x - b.x) <= 1e-6) {
          flat_caps = (last_uy > 0.0) ? 2 : 1;
        } else {
          flat_end = true;
        }
      }
      if (std::abs(a.y - b.y) <= 1e-6) {
        h_segs.push_back({cid, net, a.y, std::min(a.x, b.x),
                          std::max(a.x, b.x), core_color, core_width,
                          selected, is_ref, flat_caps, is_physical});
      } else if (std::abs(a.x - b.x) <= 1e-6) {
        v_segs.push_back({cid, net, a.x, std::min(a.y, b.y),
                          std::max(a.y, b.y), core_color, core_width,
                          selected, is_ref, flat_caps, is_physical});
      } else {
        diag_segs.push_back({QPointF(a.x, a.y), QPointF(b.x, b.y), core_color,
                             core_width, selected, is_ref, flat_end,
                             is_physical});
      }
    }
  };

  auto resolve_conn_style = [&](localroute::Id cid, std::uint64_t* out_net,
                                QColor* out_color, double* out_width,
                                bool* out_has_arrow = nullptr,
                                bool* out_is_physical = nullptr) {
    const auto cit = scene.conns->find(cid);
    const auto nit = conn_net_ids.find(cid);
    *out_net =
        nit != conn_net_ids.end()
            ? nit->second
            : (cit != scene.conns->end()
                   ? ((static_cast<std::uint64_t>(cit->second.src) << 32) |
                      cit->second.sp)
                   : cid);
    const core::CanvasSignalState* sig =
        scene.model ? scene.model->FindSignal(cid) : nullptr;
    const bool is_phys = sig && sig->type == core::SignalType::kPhysical;
    if (out_has_arrow) {
      *out_has_arrow = !is_phys;
    }
    if (out_is_physical) {
      *out_is_physical = is_phys;
    }
    *out_color = Rgba(scene.theme.block_border);
    *out_width = scene.theme.scalar_wire_world_px;
    if (is_phys) {
      *out_color = DomainColor(sig->domain, scene.physical_domains_color_enabled,
                               scene.theme);
      *out_width = ComputePhysicalWireScreenWidthPx(scene.camera.zoom());
    } else if (cit != scene.conns->end() && scene.model) {
      if (const core::CanvasBlockState* src_vis =
              scene.model->FindBlock(cit->second.src)) {
        if (src_vis->foreground_color != 0) {
          *out_color = Rgba(src_vis->foreground_color);
        }
      }
    }
  };

  std::vector<localroute::Id> sel_routed_cids;
  for (const auto& kv : *scene.routes) {
    const localroute::Id cid = kv.first;
    const localroute::Route& route = kv.second;
    if (route.points.size() < 2) {
      continue;
    }
    std::uint64_t net = 0;
    QColor core_color;
    double core_width = 1.0;
    bool is_phys = false;
    resolve_conn_style(cid, &net, &core_color, &core_width, nullptr, &is_phys);
    const bool selected =
        scene.selection && scene.selection->IsConnSelected(cid);
    if (selected) {
      sel_routed_cids.push_back(cid);
      continue;
    }
    emit_route_segs(cid, net, route.points,
                    ApplyBlockBorderZoomFade(core_color, scene.camera.zoom()),
                    core_width, false, false, !is_phys, is_phys);
  }

  const localroute::Id sel_ref_cid =
      (scene.selection &&
       scene.selection->reference_kind() == core::ReferenceSelectionKind::kConn)
          ? scene.selection->reference_conn_id()
          : 0;
  const std::size_t total_sel_count =
      scene.selection ? scene.selection->SelectionCount() : 0;
  const HighlightedBranchPlan branch_plan = BuildHighlightedBranchPlan(
      sel_routed_cids, *scene.conns, *scene.routes, conn_net_ids, no_other_sel,
      all_selected_single_net, total_sel_count >= 2, sel_ref_cid);
  for (const HighlightedBranchEntry& entry : branch_plan.entries) {
    std::uint64_t c_net = 0;
    QColor c_col;
    double c_w = 1.0;
    bool c_has_arrow = true;
    bool c_phys = false;
    resolve_conn_style(entry.conn_id, &c_net, &c_col, &c_w, &c_has_arrow,
                       &c_phys);
    emit_route_segs(entry.conn_id, c_net, entry.points, c_col, c_w, true,
                    entry.is_ref_emphasized, entry.emit_arrow && !c_phys,
                    c_phys);
  }

  const bool cut_vertical = scene.interaction.crossing_vertical_under_horizontal;
  const bool use_tunnel =
      scene.interaction.cross_style == core::CrossStyle::kTunnel &&
      scene.camera.zoom() >= 0.4;
  const double inv_zoom = 1.0 / std::max(scene.camera.zoom(), 0.2);
  const double half_gap = scene.interaction.tunnel_half_gap_px * inv_zoom;
  const double fade_len = scene.interaction.tunnel_fade_length_px * inv_zoom;
  const QColor sel_col = Rgba(scene.theme.selection);

  const double world_inv_zoom =
      1.0 / std::max(scene.camera.zoom(), 0.05);
  auto draw_crisp_ortho_1px = [&](QPointF a_world, QPointF b_world,
                                  const QColor& col) {
    const QPointF p0 = scene.camera.WorldToScreen(a_world);
    const QPointF p1 = scene.camera.WorldToScreen(b_world);
    painter.save();
    painter.resetTransform();
    painter.setRenderHint(QPainter::Antialiasing, false);
    if (std::abs(p0.y() - p1.y()) <= 0.5) {
      const int iy = static_cast<int>(std::lround((p0.y() + p1.y()) * 0.5));
      const int x0 = static_cast<int>(std::lround(std::min(p0.x(), p1.x())));
      const int x1 = static_cast<int>(std::lround(std::max(p0.x(), p1.x())));
      painter.fillRect(QRect(x0, iy, (x1 - x0) + 1, 1), col);
    } else if (std::abs(p0.x() - p1.x()) <= 0.5) {
      const int ix = static_cast<int>(std::lround((p0.x() + p1.x()) * 0.5));
      const int y0 = static_cast<int>(std::lround(std::min(p0.y(), p1.y())));
      const int y1 = static_cast<int>(std::lround(std::max(p0.y(), p1.y())));
      painter.fillRect(QRect(ix, y0, 1, (y1 - y0) + 1), col);
    } else {
      painter.setRenderHint(QPainter::Antialiasing, true);
      QPen dp(col, 1.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
      painter.setPen(dp);
      painter.drawLine(p0, p1);
    }
    painter.restore();
  };

  auto draw_round_halo_ortho = [&](QPointF a_world, QPointF b_world,
                                   const QColor& col, double w,
                                   std::uint8_t flat_caps) {
    const QPointF p0 = scene.camera.WorldToScreen(a_world);
    const QPointF p1 = scene.camera.WorldToScreen(b_world);
    QPointF q0;
    QPointF q1;
    if (std::abs(p0.y() - p1.y()) <= 0.5) {
      const double cy =
          static_cast<double>(std::lround((p0.y() + p1.y()) * 0.5)) + 0.5;
      const double x0 =
          static_cast<double>(std::lround(std::min(p0.x(), p1.x()))) + 0.5;
      const double x1 =
          static_cast<double>(std::lround(std::max(p0.x(), p1.x()))) + 0.5;
      q0 = QPointF(x0, cy);
      q1 = QPointF(x1, cy);
    } else if (std::abs(p0.x() - p1.x()) <= 0.5) {
      const double cx =
          static_cast<double>(std::lround((p0.x() + p1.x()) * 0.5)) + 0.5;
      const double y0 =
          static_cast<double>(std::lround(std::min(p0.y(), p1.y()))) + 0.5;
      const double y1 =
          static_cast<double>(std::lround(std::max(p0.y(), p1.y()))) + 0.5;
      q0 = QPointF(cx, y0);
      q1 = QPointF(cx, y1);
    } else {
      q0 = p0;
      q1 = p1;
    }
    painter.save();
    painter.resetTransform();
    painter.setRenderHint(QPainter::Antialiasing, true);
    if (flat_caps == 0) {
      QPen rp(col, w, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
      painter.setPen(rp);
      painter.setBrush(Qt::NoBrush);
      painter.drawLine(q0, q1);
    } else {
      QPen fp(col, w, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin);
      painter.setPen(fp);
      painter.setBrush(Qt::NoBrush);
      painter.drawLine(q0, q1);
      const double r = w * 0.5;
      painter.setPen(Qt::NoPen);
      painter.setBrush(col);
      if (!(flat_caps & 1)) painter.drawEllipse(q0, r, r);
      if (!(flat_caps & 2)) painter.drawEllipse(q1, r, r);
    }
    painter.restore();
  };

  auto draw_world_aa_seg = [&](QPointF pa, QPointF pb, const QColor& col,
                               double w, std::uint8_t flat_caps) {
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    if (flat_caps == 0) {
      QPen rp(col, w, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
      rp.setCosmetic(true);
      painter.setPen(rp);
      painter.setBrush(Qt::NoBrush);
      painter.drawLine(pa, pb);
    } else {
      QPen fp(col, w, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin);
      fp.setCosmetic(true);
      painter.setPen(fp);
      painter.setBrush(Qt::NoBrush);
      painter.drawLine(pa, pb);
      const double r_world = w * 0.5 * world_inv_zoom;
      painter.setPen(Qt::NoPen);
      painter.setBrush(col);
      if (!(flat_caps & 1)) painter.drawEllipse(pa, r_world, r_world);
      if (!(flat_caps & 2)) painter.drawEllipse(pb, r_world, r_world);
    }
    painter.restore();
  };

  auto draw_uncut = [&](const std::vector<OrthoSeg>& segs, bool is_horiz,
                        bool draw_selected, bool halo_pass, bool ref_only) {
    for (const OrthoSeg& s : segs) {
      if (s.selected != draw_selected) continue;
      if (draw_selected && s.is_ref != ref_only) continue;
      const QColor col = halo_pass ? sel_col : s.color;
      const QPointF pa =
          is_horiz ? QPointF(s.start, s.fixed) : QPointF(s.fixed, s.start);
      const QPointF pb =
          is_horiz ? QPointF(s.end, s.fixed) : QPointF(s.fixed, s.end);
      if (s.is_physical) {
        const double w =
            halo_pass ? ComputeSelectedPhysicalWireHaloWidthPx(
                            scene.camera.zoom(), s.is_ref)
                      : s.width;
        draw_world_aa_seg(pa, pb, col, w, s.flat_caps);
        continue;
      }
      const double w =
          halo_pass ? static_cast<double>(ComputeSelectedWireHaloWidthPx(
                          scene.camera.zoom(), s.is_ref))
                    : s.width;
      if (halo_pass) {
        draw_round_halo_ortho(pa, pb, col, w, s.flat_caps);
      } else if (std::abs(w - 1.0) <= 1e-6) {
        draw_crisp_ortho_1px(pa, pb, col);
      } else {
        QPen pen(col, w, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin);
        pen.setCosmetic(true);
        painter.setPen(pen);
        painter.drawLine(pa, pb);
      }
    }
  };

  auto draw_cut = [&](const std::vector<OrthoSeg>& cut_segs,
                      const std::vector<OrthoSeg>& cross_segs,
                      bool cut_is_vertical, bool draw_selected,
                      bool halo_pass, bool ref_only) {
    for (const OrthoSeg& seg : cut_segs) {
      if (seg.selected != draw_selected) continue;
      if (draw_selected && seg.is_ref != ref_only) continue;
      scratch.crossing_coords.clear();
      if (use_tunnel) {
        for (const OrthoSeg& cross : cross_segs) {
          if (seg.net == cross.net) {
            continue;
          }
          if (cross.fixed > seg.start + 1e-3 && cross.fixed < seg.end - 1e-3 &&
              seg.fixed > cross.start + 1e-3 &&
              seg.fixed < cross.end - 1e-3) {
            scratch.crossing_coords.push_back(cross.fixed);
          }
        }
      }

      const TunnelDecomposition decomp = ComputeTunnelCrossings(
          seg.start, seg.end, scratch.crossing_coords, half_gap, fade_len);

      const QColor col = halo_pass ? sel_col : seg.color;
      const double w =
          halo_pass
              ? (seg.is_physical
                     ? ComputeSelectedPhysicalWireHaloWidthPx(
                           scene.camera.zoom(), seg.is_ref)
                     : static_cast<double>(ComputeSelectedWireHaloWidthPx(
                           scene.camera.zoom(), seg.is_ref)))
              : seg.width;
      for (const auto& sp : decomp.solid_spans) {
        const QPointF pa = cut_is_vertical ? QPointF(seg.fixed, sp.first)
                                           : QPointF(sp.first, seg.fixed);
        const QPointF pb = cut_is_vertical ? QPointF(seg.fixed, sp.second)
                                           : QPointF(sp.second, seg.fixed);
        std::uint8_t sub_fc = 0;
        if (sp.first > seg.start + 1e-6 || (seg.flat_caps & 1)) sub_fc |= 1;
        if (sp.second < seg.end - 1e-6 || (seg.flat_caps & 2)) sub_fc |= 2;
        if (seg.is_physical) {
          draw_world_aa_seg(pa, pb, col, w, sub_fc);
        } else if (halo_pass) {
          draw_round_halo_ortho(pa, pb, col, w, sub_fc);
        } else if (std::abs(w - 1.0) <= 1e-6) {
          draw_crisp_ortho_1px(pa, pb, col);
        } else {
          QPen solid_pen(col, w, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin);
          solid_pen.setCosmetic(true);
          painter.setPen(solid_pen);
          painter.drawLine(pa, pb);
        }
      }

      for (const TunnelFadeSpan& f : decomp.fade_spans) {
        const QPointF p0 = cut_is_vertical ? QPointF(seg.fixed, f.start)
                                           : QPointF(f.start, seg.fixed);
        const QPointF p1 = cut_is_vertical ? QPointF(seg.fixed, f.end)
                                           : QPointF(f.end, seg.fixed);
        QColor c0 = col;
        c0.setAlpha((col.alpha() * f.alpha_start + 127) / 255);
        QColor c1 = col;
        c1.setAlpha((col.alpha() * f.alpha_end + 127) / 255);
        if (seg.is_physical) {
          QLinearGradient grad(p0, p1);
          grad.setColorAt(0.0, c0);
          grad.setColorAt(1.0, c1);
          painter.save();
          painter.setRenderHint(QPainter::Antialiasing, true);
          QPen fade_pen(QBrush(grad), w);
          fade_pen.setCosmetic(true);
          fade_pen.setCapStyle(Qt::FlatCap);
          painter.setPen(fade_pen);
          painter.drawLine(p0, p1);
          painter.restore();
          continue;
        }
        const QPointF sp0 = scene.camera.WorldToScreen(p0);
        const QPointF sp1 = scene.camera.WorldToScreen(p1);
        painter.save();
        painter.resetTransform();
        if (std::abs(sp0.x() - sp1.x()) <= 0.5) {
          const int ix = static_cast<int>(std::lround((sp0.x() + sp1.x()) * 0.5));
          const int y0 = static_cast<int>(std::lround(sp0.y()));
          const int y1 = static_cast<int>(std::lround(sp1.y()));
          if (w <= 1.05) {
            painter.setRenderHint(QPainter::Antialiasing, false);
            QLinearGradient grad(
                static_cast<double>(ix) + 0.5, static_cast<double>(y0) + 0.5,
                static_cast<double>(ix) + 0.5, static_cast<double>(y1) + 0.5);
            grad.setColorAt(0.0, c0);
            grad.setColorAt(1.0, c1);
            painter.fillRect(
                QRect(ix, std::min(y0, y1), 1, std::abs(y1 - y0) + 1),
                QBrush(grad));
          } else {
            const double cx = static_cast<double>(ix) + 0.5;
            const double sy0 = static_cast<double>(y0) + 0.5;
            const double sy1 = static_cast<double>(y1) + 0.5;
            painter.setRenderHint(QPainter::Antialiasing, true);
            QLinearGradient grad(cx, sy0, cx, sy1);
            grad.setColorAt(0.0, c0);
            grad.setColorAt(1.0, c1);
            QPen fp(QBrush(grad), w, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin);
            painter.setPen(fp);
            painter.drawLine(QPointF(cx, sy0), QPointF(cx, sy1));
          }
        } else if (std::abs(sp0.y() - sp1.y()) <= 0.5) {
          const int iy = static_cast<int>(std::lround((sp0.y() + sp1.y()) * 0.5));
          const int x0 = static_cast<int>(std::lround(sp0.x()));
          const int x1 = static_cast<int>(std::lround(sp1.x()));
          if (w <= 1.05) {
            painter.setRenderHint(QPainter::Antialiasing, false);
            QLinearGradient grad(
                static_cast<double>(x0) + 0.5, static_cast<double>(iy) + 0.5,
                static_cast<double>(x1) + 0.5, static_cast<double>(iy) + 0.5);
            grad.setColorAt(0.0, c0);
            grad.setColorAt(1.0, c1);
            painter.fillRect(
                QRect(std::min(x0, x1), iy, std::abs(x1 - x0) + 1, 1),
                QBrush(grad));
          } else {
            const double cy = static_cast<double>(iy) + 0.5;
            const double sx0 = static_cast<double>(x0) + 0.5;
            const double sx1 = static_cast<double>(x1) + 0.5;
            painter.setRenderHint(QPainter::Antialiasing, true);
            QLinearGradient grad(sx0, cy, sx1, cy);
            grad.setColorAt(0.0, c0);
            grad.setColorAt(1.0, c1);
            QPen fp(QBrush(grad), w, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin);
            painter.setPen(fp);
            painter.drawLine(QPointF(sx0, cy), QPointF(sx1, cy));
          }
        } else {
          painter.setRenderHint(QPainter::Antialiasing, true);
          QLinearGradient grad(sp0, sp1);
          grad.setColorAt(0.0, c0);
          grad.setColorAt(1.0, c1);
          QPen fp(QBrush(grad), w, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin);
          painter.setPen(fp);
          painter.drawLine(sp0, sp1);
        }
        painter.restore();
      }
    }
  };

  auto draw_diags = [&](bool draw_selected, bool halo_pass, bool ref_only) {
    for (const DiagSeg& d : diag_segs) {
      if (d.selected != draw_selected) continue;
      if (draw_selected && d.is_ref != ref_only) continue;
      const double w =
          halo_pass
              ? (d.is_physical
                     ? ComputeSelectedPhysicalWireHaloWidthPx(
                           scene.camera.zoom(), d.is_ref)
                     : static_cast<double>(ComputeSelectedWireHaloWidthPx(
                           scene.camera.zoom(), d.is_ref)))
              : d.width;
      const QColor col = halo_pass ? sel_col : d.color;
      if (halo_pass && d.flat_end) {
        const QPointF sp0 = scene.camera.WorldToScreen(d.a);
        const QPointF sp1 = scene.camera.WorldToScreen(d.b);
        painter.save();
        painter.resetTransform();
        painter.setRenderHint(QPainter::Antialiasing, true);
        QPen pen(col, w, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin);
        painter.setPen(pen);
        painter.setBrush(Qt::NoBrush);
        painter.drawLine(sp0, sp1);
        painter.setPen(Qt::NoPen);
        painter.setBrush(col);
        painter.drawEllipse(sp0, w * 0.5, w * 0.5);
        painter.restore();
      } else {
        painter.save();
        if (d.is_physical) {
          painter.setRenderHint(QPainter::Antialiasing, true);
        }
        QPen pen(col, w, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
        pen.setCosmetic(true);
        painter.setPen(pen);
        painter.drawLine(d.a, d.b);
        painter.restore();
      }
    }
  };

  auto draw_arrow_poly = [&](localroute::Point tip, double ux, double uy,
                             double len_w, double hw_w, bool is_halo,
                             const QColor& col, bool is_ref) {
    if (std::abs(uy) <= 1e-6 || std::abs(ux) <= 1e-6) {
      const double zoom = scene.camera.zoom();
      const QPointF screen_tip =
          scene.camera.WorldToScreen(localroute::Point{tip.x, tip.y});
      const double len_s = len_w * zoom;
      const double half_w_s = hw_w * zoom;
      QPolygonF tri_s;
      if (std::abs(uy) <= 1e-6) {
        const double cy =
            static_cast<double>(std::lround(screen_tip.y())) + 0.5;
        const double tx = screen_tip.x();
        const double bx = tx - ux * len_s;
        tri_s << QPointF(tx, cy) << QPointF(bx, cy + half_w_s)
              << QPointF(bx, cy - half_w_s);
      } else {
        const double cx =
            static_cast<double>(std::lround(screen_tip.x())) + 0.5;
        const double ty = screen_tip.y();
        const double by = ty - uy * len_s;
        tri_s << QPointF(cx, ty) << QPointF(cx + half_w_s, by)
              << QPointF(cx - half_w_s, by);
      }
      painter.save();
      painter.resetTransform();
      painter.setRenderHint(QPainter::Antialiasing, true);
      if (is_halo) {
        painter.setPen(
            MakeSelectedArrowHaloPen(col, scene.camera.zoom(), is_ref));
        painter.setBrush(Qt::NoBrush);
      } else {
        painter.setPen(Qt::NoPen);
        painter.setBrush(col);
      }
      painter.drawPolygon(tri_s);
      painter.restore();
      return;
    }
    const double nx = -uy;
    const double ny = ux;
    const QPolygonF tri({
        QPointF(tip.x, tip.y),
        QPointF(tip.x - ux * len_w + nx * hw_w,
                tip.y - uy * len_w + ny * hw_w),
        QPointF(tip.x - ux * len_w - nx * hw_w,
                tip.y - uy * len_w - ny * hw_w),
    });
    painter.setRenderHint(QPainter::Antialiasing, true);
    if (is_halo) {
      painter.setPen(
          MakeSelectedArrowHaloPen(col, scene.camera.zoom(), is_ref));
      painter.setBrush(Qt::NoBrush);
    } else {
      painter.setPen(Qt::NoPen);
      painter.setBrush(col);
    }
    painter.drawPolygon(tri);
  };

  if (cut_vertical) {
    draw_uncut(h_segs, /*is_horiz=*/true, false, false, false);
    draw_cut(v_segs, h_segs, /*cut_is_vertical=*/true, false, false, false);
    draw_diags(false, false, false);
  } else {
    draw_uncut(v_segs, /*is_horiz=*/false, false, false, false);
    draw_cut(h_segs, v_segs, /*cut_is_vertical=*/false, false, false, false);
    draw_diags(false, false, false);
  }

  // Unselected arrowheads before Selected Pass 1 so selected halos stay cleanly on top.
  if (draw_arrows_in_pass) {
    for (const auto& kv : *scene.routes) {
      if (scene.selection && scene.selection->IsConnSelected(kv.first)) {
        continue;
      }
      const core::CanvasSignalState* sig =
          scene.model ? scene.model->FindSignal(kv.first) : nullptr;
      if (sig && sig->type == core::SignalType::kPhysical) {
        continue;
      }
      const auto& pts = kv.second.points;
      if (pts.size() < 2) {
        continue;
      }
      double len = 0.0;
      double ux = 1.0;
      double uy = 0.0;
      for (std::size_t k = pts.size() - 1; k > 0; --k) {
        const double dx = pts.back().x - pts[k - 1].x;
        const double dy = pts.back().y - pts[k - 1].y;
        const double d = std::hypot(dx, dy);
        if (d > 1e-6) {
          len = d;
          ux = dx / d;
          uy = dy / d;
          break;
        }
      }
      if (len <= 1e-6) {
        continue;
      }
      QColor core_col = Rgba(scene.theme.block_border);
      if (scene.conns && scene.model) {
        const auto cit = scene.conns->find(kv.first);
        if (cit != scene.conns->end()) {
          if (const core::CanvasBlockState* src_vis =
                  scene.model->FindBlock(cit->second.src)) {
            if (src_vis->foreground_color != 0) {
              core_col = Rgba(src_vis->foreground_color);
            }
          }
        }
      }
      core_col = ApplyBlockBorderZoomFade(core_col, scene.camera.zoom());
      const AdaptiveArrowGeometry ag = ComputeAdaptiveArrowGeometry(
          arrow_len, arrow_hw, scene.theme.arrow_tip_inset_px,
          scene.camera.zoom(), len, false);
      const localroute::Point retracted_tip{
          pts.back().x - ux * ag.tip_inset_world,
          pts.back().y - uy * ag.tip_inset_world};
      draw_arrow_poly(retracted_tip, ux, uy, ag.eff_len, ag.eff_half_w, false,
                      core_col, false);
    }
    painter.setRenderHint(QPainter::Antialiasing, false);
  }

  // Selected Pass 1: all wire halos + all zoom-responsive arrowhead halos.
  if (cut_vertical) {
    painter.setRenderHint(QPainter::Antialiasing, false);
    for (bool ref_only : {false, true}) {
      draw_uncut(h_segs, true, true, true, ref_only);
      draw_cut(v_segs, h_segs, true, true, true, ref_only);
      painter.setRenderHint(QPainter::Antialiasing, true);
      draw_diags(true, true, ref_only);
      painter.setRenderHint(QPainter::Antialiasing, false);
    }
  } else {
    painter.setRenderHint(QPainter::Antialiasing, false);
    for (bool ref_only : {false, true}) {
      draw_uncut(v_segs, false, true, true, ref_only);
      draw_cut(h_segs, v_segs, false, true, true, ref_only);
      painter.setRenderHint(QPainter::Antialiasing, true);
      draw_diags(true, true, ref_only);
      painter.setRenderHint(QPainter::Antialiasing, false);
    }
  }
  if (draw_arrows_in_pass && !selected_arrows.empty()) {
    for (const SelectedArrow& ah : selected_arrows) {
      draw_arrow_poly(ah.tip, ah.ux, ah.uy, ah.eff_len, ah.eff_hw, true,
                      sel_col, ah.is_ref);
    }
    painter.setRenderHint(QPainter::Antialiasing, false);
  }

  // Selected Pass 2: all wire cores + arrowhead core bridges & solid fills.
  if (cut_vertical) {
    for (bool ref_only : {false, true}) {
      draw_uncut(h_segs, true, true, false, ref_only);
      draw_cut(v_segs, h_segs, true, true, false, ref_only);
      painter.setRenderHint(QPainter::Antialiasing, true);
      draw_diags(true, false, ref_only);
      painter.setRenderHint(QPainter::Antialiasing, false);
    }
  } else {
    for (bool ref_only : {false, true}) {
      draw_uncut(v_segs, false, true, false, ref_only);
      draw_cut(h_segs, v_segs, false, true, false, ref_only);
      painter.setRenderHint(QPainter::Antialiasing, true);
      draw_diags(true, false, ref_only);
      painter.setRenderHint(QPainter::Antialiasing, false);
    }
  }
  if (draw_arrows_in_pass && !selected_arrows.empty()) {
    for (const SelectedArrow& ah : selected_arrows) {
      if (ah.stub_len > ah.eff_len * 0.5 + 1e-6) {
        const double bridge_back = std::min(ah.eff_len, ah.stub_len);
        const QPointF b0(ah.tip.x - ah.ux * bridge_back,
                         ah.tip.y - ah.uy * bridge_back);
        const QPointF b1(ah.tip.x - ah.ux * (ah.eff_len * 0.5),
                         ah.tip.y - ah.uy * (ah.eff_len * 0.5));
        const bool is_ortho =
            std::abs(ah.ux) <= 1e-6 || std::abs(ah.uy) <= 1e-6;
        if (is_ortho) {
          draw_crisp_ortho_1px(b0, b1, ah.core_col);
        } else {
          painter.setRenderHint(QPainter::Antialiasing, true);
          QPen bridge_pen(ah.core_col, 1.0, Qt::SolidLine, Qt::RoundCap,
                          Qt::RoundJoin);
          bridge_pen.setCosmetic(true);
          painter.setPen(bridge_pen);
          painter.drawLine(b0, b1);
        }
      }
    }
    for (const SelectedArrow& ah : selected_arrows) {
      draw_arrow_poly(ah.tip, ah.ux, ah.uy, ah.eff_len, ah.eff_hw, false,
                      ah.core_col, ah.is_ref);
    }
  }

  // Solder joints at shared equipotential/source branches and 8.0 x 8.8 input arrows.
  if (scene.camera.zoom() >= 0.35) {
    constexpr double kEps = 1e-3;
    auto near_pt = [](localroute::Point a, localroute::Point b) {
      return std::abs(a.x - b.x) <= kEps && std::abs(a.y - b.y) <= kEps;
    };
    struct NetWire {
      std::uint64_t net = 0;
      localroute::Id cid = 0;
      const std::vector<localroute::Point>* pts = nullptr;
    };
    std::vector<NetWire> valid_wires;
    valid_wires.reserve(scene.routes->size());
    for (const auto& kv : *scene.routes) {
      if (kv.second.status != localroute::Status::kValid ||
          kv.second.points.size() < 2) {
        continue;
      }
      const auto nit = conn_net_ids.find(kv.first);
      const std::uint64_t nk =
          nit != conn_net_ids.end() ? nit->second : kv.first;
      valid_wires.push_back({nk, kv.first, &kv.second.points});
    }
    std::sort(valid_wires.begin(), valid_wires.end(),
              [](const NetWire& a, const NetWire& b) {
                return a.net != b.net ? a.net < b.net : a.cid < b.cid;
              });

    struct HSpan {
      double y = 0.0, x0 = 0.0, x1 = 0.0;
      std::size_t idx = 0;
    };
    struct VSpan {
      double x = 0.0, y0 = 0.0, y1 = 0.0;
      std::size_t idx = 0;
    };
    struct WireGeo {
      const std::vector<localroute::Point>* pts = nullptr;
      std::vector<HSpan> hs;
      std::vector<VSpan> vs;
    };
    auto out_dir_h = [&](const WireGeo& wg, const HSpan& s, double px,
                         unsigned away) -> unsigned {
      if (s.x0 + kEps < px && px < s.x1 - kEps) return away;
      const auto& pts = *wg.pts;
      const localroute::Point p{px, s.y};
      std::size_t v_idx = near_pt(pts[s.idx + 1], p) ? s.idx + 1 : s.idx;
      std::size_t in_idx = (v_idx == s.idx + 1) ? s.idx : s.idx + 1;
      if (v_idx == 0 || v_idx + 1 == pts.size()) return 0;
      const std::size_t o_idx = (in_idx == v_idx + 1) ? (v_idx - 1) : (v_idx + 1);
      const localroute::Point a = pts[v_idx];
      const localroute::Point b = pts[o_idx];
      if (std::abs(a.y - b.y) <= kEps) {
        return b.x > a.x ? localroute::kRight : localroute::kLeft;
      }
      return b.y > a.y ? localroute::kDown : localroute::kUp;
    };
    auto out_dir_v = [&](const WireGeo& wg, const VSpan& s, double py,
                         unsigned away) -> unsigned {
      if (s.y0 + kEps < py && py < s.y1 - kEps) return away;
      const auto& pts = *wg.pts;
      const localroute::Point p{s.x, py};
      std::size_t v_idx = near_pt(pts[s.idx + 1], p) ? s.idx + 1 : s.idx;
      std::size_t in_idx = (v_idx == s.idx + 1) ? s.idx : s.idx + 1;
      if (v_idx == 0 || v_idx + 1 == pts.size()) return 0;
      const std::size_t o_idx = (in_idx == v_idx + 1) ? (v_idx - 1) : (v_idx + 1);
      const localroute::Point a = pts[v_idx];
      const localroute::Point b = pts[o_idx];
      if (std::abs(a.x - b.x) <= kEps) {
        return b.y > a.y ? localroute::kDown : localroute::kUp;
      }
      return b.x > a.x ? localroute::kRight : localroute::kLeft;
    };

    std::vector<localroute::Point> raw_joints;
    for (std::size_t gs = 0; gs < valid_wires.size();) {
      std::size_t ge = gs + 1;
      while (ge < valid_wires.size() &&
             valid_wires[ge].net == valid_wires[gs].net) {
        ++ge;
      }
      if (ge - gs >= 2) {
        std::vector<WireGeo> wgs;
        std::vector<localroute::Point> terms;
        wgs.reserve(ge - gs);
        terms.reserve((ge - gs) * 2);
        for (std::size_t k = gs; k < ge; ++k) {
          WireGeo g;
          g.pts = valid_wires[k].pts;
          const auto& pts = *g.pts;
          terms.push_back(pts.front());
          terms.push_back(pts.back());
          for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
            if (std::abs(pts[i].y - pts[i + 1].y) <= kEps &&
                std::abs(pts[i].x - pts[i + 1].x) > kEps) {
              g.hs.push_back({0.5 * (pts[i].y + pts[i + 1].y),
                              std::min(pts[i].x, pts[i + 1].x),
                              std::max(pts[i].x, pts[i + 1].x), i});
            } else if (std::abs(pts[i].x - pts[i + 1].x) <= kEps &&
                       std::abs(pts[i].y - pts[i + 1].y) > kEps) {
              g.vs.push_back({0.5 * (pts[i].x + pts[i + 1].x),
                              std::min(pts[i].y, pts[i + 1].y),
                              std::max(pts[i].y, pts[i + 1].y), i});
            }
          }
          wgs.push_back(std::move(g));
        }
        auto push_j = [&](localroute::Point pt) {
          for (const localroute::Point& t : terms) {
            if (near_pt(pt, t)) return;
          }
          raw_joints.push_back(pt);
        };
        for (std::size_t i = 0; i < wgs.size(); ++i) {
          for (std::size_t j = i + 1; j < wgs.size(); ++j) {
            auto chk_v = [&](const WireGeo& sw, const WireGeo& gw) {
              const auto& pts = *sw.pts;
              for (std::size_t k = 1; k + 1 < pts.size(); ++k) {
                const localroute::Point p = pts[k];
                if (near_pt(p, gw.pts->front()) || near_pt(p, gw.pts->back())) {
                  continue;
                }
                bool hit = false;
                for (const auto& h : gw.hs) {
                  if (std::abs(p.y - h.y) <= kEps && h.x0 + kEps < p.x &&
                      p.x < h.x1 - kEps) {
                    hit = true;
                    break;
                  }
                }
                if (!hit) {
                  for (const auto& v : gw.vs) {
                    if (std::abs(p.x - v.x) <= kEps && v.y0 + kEps < p.y &&
                        p.y < v.y1 - kEps) {
                      hit = true;
                      break;
                    }
                  }
                }
                if (hit) push_j(p);
              }
            };
            chk_v(wgs[i], wgs[j]);
            chk_v(wgs[j], wgs[i]);
            for (const auto& h1 : wgs[i].hs) {
              for (const auto& h2 : wgs[j].hs) {
                if (std::abs(h1.y - h2.y) > kEps) continue;
                const double ox0 = std::max(h1.x0, h2.x0);
                const double ox1 = std::min(h1.x1, h2.x1);
                if (ox1 - ox0 <= kEps) continue;
                const double my = 0.5 * (h1.y + h2.y);
                const unsigned dl1 = out_dir_h(wgs[i], h1, ox0, localroute::kLeft);
                const unsigned dl2 = out_dir_h(wgs[j], h2, ox0, localroute::kLeft);
                if (dl1 && dl2 && dl1 != dl2) push_j({ox0, my});
                const unsigned dr1 = out_dir_h(wgs[i], h1, ox1, localroute::kRight);
                const unsigned dr2 = out_dir_h(wgs[j], h2, ox1, localroute::kRight);
                if (dr1 && dr2 && dr1 != dr2) push_j({ox1, my});
              }
            }
            for (const auto& v1 : wgs[i].vs) {
              for (const auto& v2 : wgs[j].vs) {
                if (std::abs(v1.x - v2.x) > kEps) continue;
                const double oy0 = std::max(v1.y0, v2.y0);
                const double oy1 = std::min(v1.y1, v2.y1);
                if (oy1 - oy0 <= kEps) continue;
                const double mx = 0.5 * (v1.x + v2.x);
                const unsigned du1 = out_dir_v(wgs[i], v1, oy0, localroute::kUp);
                const unsigned du2 = out_dir_v(wgs[j], v2, oy0, localroute::kUp);
                if (du1 && du2 && du1 != du2) push_j({mx, oy0});
                const unsigned dd1 = out_dir_v(wgs[i], v1, oy1, localroute::kDown);
                const unsigned dd2 = out_dir_v(wgs[j], v2, oy1, localroute::kDown);
                if (dd1 && dd2 && dd1 != dd2) push_j({mx, oy1});
              }
            }
          }
        }
      }
      gs = ge;
    }
    std::sort(raw_joints.begin(), raw_joints.end(),
              [](localroute::Point a, localroute::Point b) {
                return a.x != b.x ? a.x < b.x : a.y < b.y;
              });
    std::vector<localroute::Point> dedup_joints;
    for (const localroute::Point pt : raw_joints) {
      bool dup = false;
      for (std::size_t k = dedup_joints.size(); k > 0; --k) {
        if (pt.x - dedup_joints[k - 1].x > kEps) break;
        if (std::abs(pt.y - dedup_joints[k - 1].y) <= kEps) {
          dup = true;
          break;
        }
      }
      if (!dup) dedup_joints.push_back(pt);
    }
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setPen(Qt::NoPen);
    painter.setBrush(
        ApplyBlockBorderZoomFade(Rgba(scene.theme.block_border), scene.camera.zoom()));
    const double joint_r = 2.6 * inv_zoom;
    for (const localroute::Point pt : dedup_joints) {
      painter.drawEllipse(QPointF(pt.x, pt.y), joint_r, joint_r);
    }

    if (scene.model && scene.model->show_signal_dimensions() &&
        scene.camera.zoom() * 9.0 >= scene.theme.text_lod_screen_px) {
      QFont df(QStringLiteral("Arial"));
      df.setPixelSize(9);
      for (const auto& kv : *scene.routes) {
        if (kv.second.points.size() < 2) {
          continue;
        }
        const core::CanvasSignalState* sig = scene.model->FindSignal(kv.first);
        if (!sig || sig->signal_dimension <= 1) {
          continue;
        }
        const QString dim_text = QString::number(sig->signal_dimension);
        const double pw =
            std::max(12.0, static_cast<double>(dim_text.size()) * 6.5 + 5.0);
        constexpr double kPh = 12.0;
        for (const core::SignalDimensionAnchor& dp :
             core::ComputeSignalDimensionAnchors(kv.second.points, inv_zoom)) {
          const QPointF sp = scene.camera.WorldToScreen(dp.point);
          const double bx = dp.is_vertical ? (sp.x() + 4.0) : (sp.x() - pw * 0.5);
          const double by = dp.is_vertical
                                ? (sp.y() - kPh * 0.5)
                                : (dp.is_target_end ? (sp.y() - kPh - 5.0)
                                                    : (sp.y() - kPh * 0.5 - 2.0));
          const QRectF badge_s(bx, by, pw, kPh);
          painter.save();
          painter.resetTransform();
          painter.setPen(QPen(QColor(148, 163, 184, 190), 0.9));
          painter.setBrush(QColor(248, 250, 252, 232));
          painter.drawRoundedRect(badge_s, 2.5, 2.5);
          painter.setFont(df);
          painter.setPen(Rgba(scene.theme.block_border));
          painter.drawText(badge_s, Qt::AlignCenter, dim_text);
          painter.restore();
        }
      }
    }
  }
}

void BlockAndAnnotationPass::Render(QPainter& painter,
                                    const RenderSceneSnapshot& scene,
                                    RenderFrameScratch& /*scratch*/,
                                    RenderCacheManager& cache) const {
  ApplyCameraTransform(painter, scene.camera);
  const localroute::Rect vp = scene.camera.VisibleWorldRect();
  const double zoom = scene.camera.zoom();

  if (scene.blocks) {
    std::unordered_set<std::uint64_t> connected_pins;
    if (scene.conns) {
      connected_pins.reserve(scene.conns->size() * 2);
      for (const auto& ckv : *scene.conns) {
        const localroute::Conn& c = ckv.second;
        connected_pins.insert((static_cast<std::uint64_t>(c.src) << 32) |
                              static_cast<std::uint64_t>(c.sp));
        connected_pins.insert((static_cast<std::uint64_t>(c.dst) << 32) |
                              static_cast<std::uint64_t>(c.dp));
      }
    }
    for (const auto& kv : *scene.blocks) {
      const localroute::Block& block = kv.second;
      if (block.rect.r < vp.l - 12.0 || block.rect.l > vp.r + 12.0 ||
          block.rect.b < vp.t - 12.0 || block.rect.t > vp.b + 12.0) {
        continue;
      }
      const core::CanvasBlockState* visual =
          scene.model ? scene.model->FindBlock(block.id) : nullptr;
      const core::BlockShape shape =
          visual ? visual->shape : core::BlockShape::kStandardRect;
      const QRectF rect(block.rect.l, block.rect.t,
                        block.rect.r - block.rect.l,
                        block.rect.b - block.rect.t);

      // Screen-constant soft drop shadow (7-layer spread, LOD & theme gated).
      const bool is_busbar =
          shape == core::BlockShape::kBusbar ||
          (visual && visual->kind == core::BlockKind::kBusbar);
      const bool borderless_power =
          visual && IsBorderlessPowerGridSymbol(visual->type_id);
      const bool draw_shadow =
          scene.theme.modern_theme_enabled &&
          zoom >= scene.theme.shadow_lod_min_zoom &&
          (!visual || visual->shadow_enabled);
      if (draw_shadow && shape != core::BlockShape::kNarrowBar && !is_busbar &&
          !borderless_power) {
        const double inv_zoom = 1.0 / std::max(zoom, 0.05);
        const double sh_scale = ComputeSoftShadowScale(zoom);
        const double dx = kSoftShadowOffsetXPx * sh_scale * inv_zoom;
        const double dy = kSoftShadowOffsetYPx * sh_scale * inv_zoom;
        const bool accent = visual && visual->show_shadow_accent;
        const QColor custom_base =
            (visual && visual->shadow_color != 0)
                ? Rgba(visual->shadow_color)
                : QColor(0, 0, 0, accent ? 24 : 12);
        painter.save();
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.setPen(Qt::NoPen);
        for (std::size_t li = 0; li < kSoftShadowLayers.size(); ++li) {
          const SoftShadowLayer& layer = kSoftShadowLayers[li];
          const double sp = layer.spread_px * sh_scale * inv_zoom;
          QColor layer_col = custom_base;
          if (!(visual && visual->shadow_color != 0)) {
            layer_col.setAlpha(accent ? layer.accent_alpha : layer.normal_alpha);
          } else {
            const double scale =
                static_cast<double>(li + 1) / static_cast<double>(kSoftShadowLayers.size());
            layer_col.setAlpha(std::max(2, static_cast<int>(std::lround(custom_base.alpha() * 0.45 * scale))));
          }
          painter.setBrush(layer_col);
          DrawBlockShapeOutline(
              painter, shape,
              rect.translated(dx, dy).adjusted(-sp, -sp, sp, sp), visual, true);
        }
        painter.restore();
      }

      const QColor fill =
          (visual && visual->fill_color != 0)
              ? Rgba(visual->fill_color)
              : Rgba(scene.theme.block_fill);
      const bool is_phys =
          visual && (visual->domain != core::PhysicalDomain::kNone ||
                     visual->kind == core::BlockKind::kPhysicalComponent ||
                     visual->kind == core::BlockKind::kBusbar);
      QColor border =
          (visual && visual->foreground_color != 0)
              ? Rgba(visual->foreground_color)
              : Rgba(scene.theme.block_border);
      if (visual && visual->foreground_color == 0 && is_phys &&
          visual->domain != core::PhysicalDomain::kNone) {
        border = DomainColor(visual->domain,
                             scene.physical_domains_color_enabled, scene.theme);
      }
      const double border_w = ComputeBlockBorderScreenWidthPx(
          zoom, scene.theme.block_border_world_px);
      const bool round_shape =
          shape == core::BlockShape::kPill ||
          shape == core::BlockShape::kGainTriangle ||
          shape == core::BlockShape::kSumCircle ||
          shape == core::BlockShape::kInBusElement ||
          shape == core::BlockShape::kOutBusElement;
      painter.setRenderHint(QPainter::Antialiasing,
                            round_shape || zoom < 1.0);
      const bool multi_domain =
          is_phys && scene.physical_domains_color_enabled &&
          (!visual || visual->foreground_color == 0) &&
          visual->domain != core::PhysicalDomain::kNone &&
          visual->secondary_domain != core::PhysicalDomain::kNone &&
          visual->secondary_domain != visual->domain;
      const bool is_bus_bar =
          shape == core::BlockShape::kNarrowBar && visual &&
          (visual->kind == core::BlockKind::kBusCreator ||
           visual->kind == core::BlockKind::kBusSelector);
      const bool is_solid_narrow_bar =
          shape == core::BlockShape::kNarrowBar && !is_bus_bar;
      const bool use_snapped_rect =
          zoom >= 1.0 && !is_busbar && !borderless_power &&
          (IsAxisAlignedRectBlockShape(shape) || is_solid_narrow_bar);
      if (use_snapped_rect) {
        const QRectF sr = scene.camera.WorldToScreen(block.rect);
        if (is_solid_narrow_bar) {
          const QColor bar_accent =
              (visual && visual->foreground_color != 0)
                  ? Rgba(visual->foreground_color)
                  : border;
          DrawSnappedRectBlockBorder(painter, sr, zoom,
                                     scene.theme.block_border_world_px,
                                     QBrush(bar_accent), bar_accent,
                                     bar_accent);
        } else {
          const QColor left_col =
              multi_domain ? DomainColor(visual->domain, true, scene.theme)
                           : border;
          const QColor right_col =
              multi_domain
                  ? DomainColor(visual->secondary_domain, true, scene.theme)
                  : border;
          DrawSnappedRectBlockBorder(painter, sr, zoom,
                                     scene.theme.block_border_world_px,
                                     QBrush(fill), left_col, right_col);
          if ((shape == core::BlockShape::kSubsystem ||
               shape == core::BlockShape::kModelReference) &&
              rect.width() > 14.0 && rect.height() > 14.0) {
            QPen inner_pen(border, std::max(0.7, border_w * 0.75));
            inner_pen.setCosmetic(true);
            painter.setPen(inner_pen);
            painter.setBrush(Qt::NoBrush);
            painter.drawRect(rect.adjusted(4.0, 4.0, -4.0, -4.0));
          }
        }
      } else if (multi_domain) {
        painter.setPen(Qt::NoPen);
        painter.setBrush(fill);
        DrawBlockShapeOutline(painter, shape, rect, visual, false);
        const double mid_x = rect.center().x();
        painter.save();
        painter.setClipRect(QRectF(rect.left() - 2.0, rect.top() - 2.0,
                                   mid_x - rect.left() + 2.0,
                                   rect.height() + 4.0));
        QPen left_pen(DomainColor(visual->domain, true, scene.theme), border_w);
        left_pen.setCosmetic(true);
        left_pen.setJoinStyle(Qt::MiterJoin);
        painter.setPen(left_pen);
        painter.setBrush(Qt::NoBrush);
        DrawBlockShapeOutline(painter, shape, rect, visual, false);
        painter.restore();

        painter.save();
        painter.setClipRect(QRectF(mid_x, rect.top() - 2.0,
                                   rect.right() - mid_x + 2.0,
                                   rect.height() + 4.0));
        QPen right_pen(
            DomainColor(visual->secondary_domain, true, scene.theme), border_w);
        right_pen.setCosmetic(true);
        right_pen.setJoinStyle(Qt::MiterJoin);
        painter.setPen(right_pen);
        painter.setBrush(Qt::NoBrush);
        DrawBlockShapeOutline(painter, shape, rect, visual, false);
        painter.restore();
      } else if (is_busbar) {
        painter.save();
        DrawBusbarShape(painter, rect, visual, scene.theme, false);
        painter.restore();
      } else if (borderless_power) {
        // Borderless IEEE/IEC power-grid symbols paint their own stroke/fill.
      } else if (shape == core::BlockShape::kNarrowBar) {
        const QColor base_bar_accent =
            (visual && visual->foreground_color != 0)
                ? Rgba(visual->foreground_color)
                : (is_bus_bar ? Rgba(scene.theme.reference) : border);
        const QColor bar_accent =
            is_bus_bar ? base_bar_accent
                       : ApplyBlockBorderZoomFade(base_bar_accent, zoom);
        if (is_bus_bar) {
          const QRectF bar = rect;
          const QColor bar_fill = (visual && visual->fill_color != 0)
                                      ? Rgba(visual->fill_color)
                                      : QColor(239, 246, 255);
          QPen bus_pen(bar_accent, 1.5, Qt::SolidLine, Qt::SquareCap,
                       Qt::MiterJoin);
          bus_pen.setCosmetic(true);
          painter.setPen(bus_pen);
          painter.setBrush(bar_fill);
          painter.drawRect(bar);
          QPen spine_pen(bar_accent, 1.0, Qt::SolidLine, Qt::FlatCap);
          spine_pen.setCosmetic(true);
          painter.setPen(spine_pen);
          painter.drawLine(QPointF(bar.center().x(), bar.top() + 2.5),
                           QPointF(bar.center().x(), bar.bottom() - 2.5));
        } else {
          painter.setPen(Qt::NoPen);
          painter.setBrush(bar_accent);
          painter.drawRect(rect);
        }
      } else {
        const QColor stroked_border =
            !is_phys ? ApplyBlockBorderZoomFade(border, zoom) : border;
        QPen border_pen(stroked_border, border_w);
        border_pen.setCosmetic(true);
        border_pen.setJoinStyle(Qt::MiterJoin);
        painter.setPen(border_pen);
        painter.setBrush(QBrush(fill));
        DrawBlockShapeOutline(painter, shape, rect, visual, false);
      }

      if (visual &&
          (!visual->content_preview.empty() ||
           !visual->content_preview_wires.empty()) &&
          core::ShouldRenderContentPreview(
              *visual, rect.width(), rect.height(), zoom, scene.nesting_depth,
              scene.theme.modern_theme_enabled, scene.theme)) {
        const QImage& preview =
            cache.GetOrBuildPreview(block.id, *visual, scene.theme);
        painter.drawImage(rect.adjusted(6.0, 6.0, -6.0, -6.0), preview);
      }

      if (visual && zoom >= 0.25 && shape != core::BlockShape::kNarrowBar &&
          !is_busbar) {
        const QString font_family =
            visual->font_family.empty()
                ? QString()
                : QString::fromUtf8(visual->font_family.c_str());
        const double base_pt =
            visual->font_size > 0 ? static_cast<double>(visual->font_size) : 10.0;
        const QFont face_font = MakeCanvasFont(font_family, base_pt);
        painter.setFont(face_font);
        const bool is_obstacle = block.pins.empty() && !is_busbar;
        const bool special_vector =
            visual->kind == core::BlockKind::kScope ||
            visual->kind == core::BlockKind::kUnitDelay ||
            visual->kind == core::BlockKind::kPhysicalComponent ||
            visual->kind == core::BlockKind::kDataStoreRead ||
            visual->kind == core::BlockKind::kDataStoreWrite ||
            visual->kind == core::BlockKind::kObstacle ||
            visual->type_id == "builtin.sources.step" ||
            visual->type_id == "builtin.sources.pulse" ||
            is_obstacle;
        if (special_vector) {
          painter.save();
          painter.setRenderHint(QPainter::Antialiasing, true);
          DrawBlockVectorSymbol(painter, *visual, rect, border, face_font,
                                is_obstacle, scene.theme);
          painter.restore();
        } else if (!visual->main_parameter.empty() &&
                   zoom * base_pt >= scene.theme.text_lod_screen_px) {
          const QFont screen_font =
              MakeCanvasFont(font_family, std::max(1.0, base_pt * zoom));
          const QString text = FormatBlockFaceParameter(
              *visual, screen_font, std::max(0.0, (rect.width() - 8.0) * zoom));
          const QRectF scr_text_r = scene.camera.WorldToScreen(
              localroute::Rect{rect.left() + 2.0, rect.top() + 1.0,
                               rect.right() - 2.0, rect.bottom() - 1.0});
          painter.save();
          painter.resetTransform();
          painter.setRenderHint(QPainter::TextAntialiasing, true);
          painter.setFont(screen_font);
          painter.setPen(Rgba(scene.theme.block_border));
          painter.drawText(scr_text_r, Qt::AlignCenter, text);
          painter.restore();
        }
      }

      // Draw physical conserving ports & busbar solder dots after internal
      // vector symbols so lead stubs never overwrite unconnected port squares.
      if (is_phys && zoom >= scene.theme.icon_lod_zoom) {
        const int turns = visual ? ((visual->quarter_turns % 4) + 4) % 4 : 0;
        const bool vert_bus =
            (rect.height() > rect.width() + 1e-6) ||
            (std::abs(rect.height() - rect.width()) <= 1e-6 && (turns % 2) != 0);
        for (const localroute::Pin& pin : block.pins) {
          const std::uint64_t pk =
              (static_cast<std::uint64_t>(block.id) << 32) |
              static_cast<std::uint64_t>(pin.id);
          const double px = block.rect.l + pin.x * rect.width();
          const double py = block.rect.t + pin.y * rect.height();
          if (connected_pins.count(pk)) {
            if (is_busbar) {
              const QPointF center_pt =
                  vert_bus ? QPointF(rect.center().x(), py)
                           : QPointF(px, rect.center().y());
              const QColor bus_col = ResolveBusbarColor(visual, scene.theme);
              const QColor stem_col = ApplyBlockBorderZoomFade(bus_col, zoom);
              painter.save();
              painter.setRenderHint(QPainter::Antialiasing, true);
              QPen stem_pen(stem_col, ComputePhysicalWireScreenWidthPx(zoom, 1.4),
                            Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
              stem_pen.setCosmetic(true);
              painter.setPen(stem_pen);
              painter.drawLine(QPointF(px, py), center_pt);
              painter.setPen(Qt::NoPen);
              painter.setBrush(stem_col);
              painter.drawEllipse(center_pt, 3.0, 3.0);
              painter.restore();
            }
            continue;
          }
          if (is_busbar) {
            continue;
          }
          const auto ps_it = visual->physical_signal_pins.find(pin.id);
          const bool is_phys_sig =
              ps_it != visual->physical_signal_pins.end() && ps_it->second;
          const core::PhysicalDomain pin_domain =
              (multi_domain && pin.x > 0.5) ? visual->secondary_domain
                                            : visual->domain;
          const QColor pin_col =
              (visual && visual->foreground_color != 0)
                  ? Rgba(visual->foreground_color)
                  : DomainColor(pin_domain, scene.physical_domains_color_enabled,
                                scene.theme);
          QPen p_pen(pin_col, 1.2);
          p_pen.setCosmetic(true);
          painter.setPen(p_pen);
          painter.setBrush(fill);
          if (is_phys_sig) {
            const core::PinSide side = core::ClassifyPinSide(pin);
            const localroute::Point outward = core::PinOutwardNormal(side);
            const double tx = -outward.y;
            const double ty = outward.x;
            const double s = 3.2 / std::max(zoom, 0.25);
            const QPolygonF tri({
                QPointF(px + tx * s, py + ty * s),
                QPointF(px + outward.x * s * 1.35, py + outward.y * s * 1.35),
                QPointF(px - tx * s, py - ty * s),
            });
            painter.drawPolygon(tri);
          } else {
            const double h = 2.8 / std::max(zoom, 0.25);
            painter.drawRect(QRectF(px - h, py - h, 2.0 * h, 2.0 * h));
          }
        }
      }

      const bool is_selected =
          scene.selection && scene.selection->IsBlockSelected(block.id);
      const bool is_hovered = (block.id == scene.hovered_block_id);
      if (scene.model && visual &&
          scene.model->BlockShouldShowName(block.id, is_hovered, is_selected) &&
          zoom * 9.0 >= scene.theme.text_lod_screen_px) {
        const QString name_family =
            visual->font_family.empty()
                ? QString()
                : QString::fromUtf8(visual->font_family.c_str());
        const QFont screen_font =
            MakeCanvasFont(name_family, std::max(1.0, 9.0 * zoom));
        const QFontMetricsF nfm(screen_font);
        const QString name_str = QString::fromUtf8(
            visual->name.data(), static_cast<int>(visual->name.size()));
        const QRectF scr_blk = scene.camera.WorldToScreen(block.rect);
        const double tw = std::max(12.0 * zoom, nfm.horizontalAdvance(name_str)) +
                          8.0 * std::clamp(zoom, 0.5, 2.5);
        const double th = std::max(12.0 * zoom, nfm.height()) +
                          4.0 * std::clamp(zoom, 0.5, 2.5);
        QRectF scr_name;
        int align = Qt::AlignCenter;
        switch (visual->name_placement) {
          case core::NamePlacement::kAbove:
            scr_name = QRectF(scr_blk.center().x() - tw * 0.5,
                              scr_blk.top() - th - 2.0 * zoom, tw, th);
            break;
          case core::NamePlacement::kBelow:
            scr_name = QRectF(scr_blk.center().x() - tw * 0.5,
                              scr_blk.bottom() + 2.0 * zoom, tw, th);
            break;
          case core::NamePlacement::kLeft:
            scr_name = QRectF(scr_blk.left() - tw - 4.0 * zoom,
                              scr_blk.center().y() - th * 0.5, tw, th);
            align = Qt::AlignRight | Qt::AlignVCenter;
            break;
          case core::NamePlacement::kRight:
            scr_name = QRectF(scr_blk.right() + 4.0 * zoom,
                              scr_blk.center().y() - th * 0.5, tw, th);
            align = Qt::AlignLeft | Qt::AlignVCenter;
            break;
        }
        painter.save();
        painter.resetTransform();
        painter.setRenderHint(QPainter::TextAntialiasing, true);
        painter.setFont(screen_font);
        painter.setPen((is_selected || is_hovered)
                           ? Rgba(scene.theme.selected_block_name)
                           : Rgba(scene.theme.block_border));
        painter.drawText(scr_name, align, name_str);
        painter.restore();
      }
    }
  }

  if (scene.model && zoom >= 0.25) {
    for (const core::CanvasAnnotation& ann : scene.model->annotations()) {
      if (ann.kind == core::CanvasAnnotationKind::kArea) {
        continue;
      }
      if (ann.rect.r < vp.l || ann.rect.l > vp.r || ann.rect.b < vp.t ||
          ann.rect.t > vp.b) {
        continue;
      }
      const QRectF r(ann.rect.l, ann.rect.t, ann.rect.r - ann.rect.l,
                     ann.rect.b - ann.rect.t);
      if (ann.kind == core::CanvasAnnotationKind::kMarkup) {
        painter.setPen(QPen(QColor(147, 197, 253), 1.0));
        painter.setBrush(Rgba(scene.theme.markup_fill));
        painter.drawRoundedRect(r, 4.0, 4.0);
      } else {
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(255, 255, 255, 230));
        painter.drawRect(r);
      }
      if (!ann.text.empty()) {
        painter.setPen(Rgba(scene.theme.block_border));
        painter.drawText(r.adjusted(4.0, 2.0, -4.0, -2.0),
                         Qt::AlignLeft | Qt::AlignTop | Qt::TextWordWrap,
                         QString::fromUtf8(ann.text.data(),
                                           static_cast<int>(ann.text.size())));
      }
    }
  }
}

void InteractionPreviewPass::Render(QPainter& painter,
                                    const RenderSceneSnapshot& scene,
                                    RenderFrameScratch& /*scratch*/,
                                    RenderCacheManager& /*cache*/) const {
  if (!scene.tool_overlay_callback) {
    return;
  }
  ApplyCameraTransform(painter, scene.camera);
  scene.tool_overlay_callback(painter);
}

void ScreenOverlayPass::Render(QPainter& painter,
                               const RenderSceneSnapshot& scene,
                               RenderFrameScratch& /*scratch*/,
                               RenderCacheManager& /*cache*/) const {
  if (scene.simulation_visual_preview_enabled && scene.model && scene.routes) {
    QFont vf(QStringLiteral("Consolas"), 8);
    painter.setFont(vf);
    const QFontMetricsF fm(vf);
    for (const auto& kv : *scene.routes) {
      const core::CanvasSignalState* sig = scene.model->FindSignal(kv.first);
      if (!sig || !sig->simulation_value_visible ||
          kv.second.points.size() < 2) {
        continue;
      }
      const auto& pts = kv.second.points;
      const localroute::Point& mid = pts[pts.size() / 2];
      const QPointF sp = scene.camera.WorldToScreen(mid);
      const std::string text_str =
          core::PortValueStateDisplayText(sig->value_state, sig->value_text);
      const QString text =
          QString::fromUtf8(text_str.data(), static_cast<int>(text_str.size()));
      const double w = std::max(54.0, fm.horizontalAdvance(text) + 14.0);
      const QRectF bubble(sp.x() + 6.0, sp.y() + 6.0, w, 20.0);
      const bool muted = core::PortValueStateIsMuted(sig->value_state);
      QFont row_font = vf;
      row_font.setItalic(muted);
      painter.setFont(row_font);
      painter.setPen(QPen(QColor(148, 163, 184), 1.0));
      painter.setBrush(QColor(255, 255, 255, 245));
      painter.drawRoundedRect(bubble, 4.0, 4.0);
      painter.setPen(muted ? QColor(100, 116, 139) : QColor(30, 41, 59));
      painter.drawText(bubble.adjusted(6.0, 0.0, -6.0, 0.0),
                       Qt::AlignVCenter | Qt::AlignLeft, text);
    }
  }
  if (!scene.selection || !scene.blocks ||
      scene.selection->selected_blocks().empty()) {
    return;
  }
  const bool draw_ref_brackets =
      scene.selection->SelectionCount() >= 2 &&
      scene.selection->reference_kind() == core::ReferenceSelectionKind::kBlock;
  const double zoom = scene.camera.zoom();
  const double sel_outline_w = ComputeBlockSelectionOutlineWidthPx(zoom);
  const double ref_outset =
      std::max(scene.theme.reference_outset_px, sel_outline_w + 4.0);
  for (localroute::Id id : scene.selection->selected_blocks()) {
    const auto bit = scene.blocks->find(id);
    if (bit == scene.blocks->end()) {
      continue;
    }
    const QRectF sr = scene.camera.WorldToScreen(bit->second.rect);
    DrawBlockSelectionFrame(painter, sr, zoom,
                            scene.theme.block_border_world_px,
                            Rgba(scene.theme.selection),
                            Rgba(scene.theme.selection_glow), true);

    if (draw_ref_brackets && id == scene.selection->reference_block_id()) {
      const QRectF outer =
          ComputeSnappedBlockFrame(sr, zoom, scene.theme.block_border_world_px)
              .border_outer;
      const QRectF rr =
          outer.adjusted(-ref_outset, -ref_outset, ref_outset, ref_outset);
      const double arm = scene.theme.reference_arm_px;
      QPen ref_pen(Rgba(scene.theme.selection), 1.5, Qt::SolidLine,
                   Qt::SquareCap);
      ref_pen.setCosmetic(true);
      painter.setPen(ref_pen);
      painter.drawLine(rr.topLeft(), rr.topLeft() + QPointF(arm, 0.0));
      painter.drawLine(rr.topLeft(), rr.topLeft() + QPointF(0.0, arm));
      painter.drawLine(rr.topRight(), rr.topRight() + QPointF(-arm, 0.0));
      painter.drawLine(rr.topRight(), rr.topRight() + QPointF(0.0, arm));
      painter.drawLine(rr.bottomLeft(), rr.bottomLeft() + QPointF(arm, 0.0));
      painter.drawLine(rr.bottomLeft(), rr.bottomLeft() + QPointF(0.0, -arm));
      painter.drawLine(rr.bottomRight(), rr.bottomRight() + QPointF(-arm, 0.0));
      painter.drawLine(rr.bottomRight(), rr.bottomRight() + QPointF(0.0, -arm));
    }
  }
}

}  // namespace canvas::render
