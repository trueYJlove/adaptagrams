#include "canvas/render/render_passes.h"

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
};

void DrawBlockShapeOutline(QPainter& painter, core::BlockShape shape,
                           const QRectF& r) {
  switch (shape) {
    case core::BlockShape::kPill: {
      const double rad = std::min(r.width(), r.height()) * 0.48;
      painter.drawRoundedRect(r, rad, rad);
      break;
    }
    case core::BlockShape::kGainTriangle: {
      const QPolygonF tri({QPointF(r.left(), r.top()),
                           QPointF(r.right(), r.center().y()),
                           QPointF(r.left(), r.bottom())});
      painter.drawPolygon(tri);
      break;
    }
    case core::BlockShape::kSumCircle: {
      const double d = std::min(r.width(), r.height());
      painter.drawEllipse(
          QRectF(r.center().x() - d * 0.5, r.center().y() - d * 0.5, d, d));
      break;
    }
    case core::BlockShape::kSubsystem:
    case core::BlockShape::kModelReference: {
      painter.drawRect(r);
      if (r.width() > 14.0 && r.height() > 14.0) {
        painter.drawRect(r.adjusted(4.0, 4.0, -4.0, -4.0));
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
      painter.drawRect(r);
      break;
  }
}

}  // namespace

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

  std::vector<OrthoSeg> h_segs;
  std::vector<OrthoSeg> v_segs;
  h_segs.reserve(scene.routes->size() * 2);
  v_segs.reserve(scene.routes->size() * 2);

  for (const auto& kv : *scene.routes) {
    const localroute::Id cid = kv.first;
    const localroute::Route& route = kv.second;
    if (route.points.size() < 2) {
      continue;
    }
    const auto cit = scene.conns->find(cid);
    const auto nit = conn_net_ids.find(cid);
    const std::uint64_t net =
        nit != conn_net_ids.end()
            ? nit->second
            : (cit != scene.conns->end()
                   ? ((static_cast<std::uint64_t>(cit->second.src) << 32) |
                      cit->second.sp)
                   : cid);
    const core::CanvasSignalState* sig =
        scene.model ? scene.model->FindSignal(cid) : nullptr;
    const bool selected =
        scene.selection && scene.selection->IsConnSelected(cid);

    QColor color = selected ? Rgba(scene.theme.reference)
                            : Rgba(scene.theme.block_border);
    double width = 1.0;
    if (!selected && sig && sig->type == core::SignalType::kPhysical) {
      color = DomainColor(sig->domain, scene.physical_domains_color_enabled,
                          scene.theme);
      width = 1.6;
    } else if (!selected && cit != scene.conns->end() && scene.model) {
      if (const core::CanvasBlockState* src_vis =
              scene.model->FindBlock(cit->second.src)) {
        if (src_vis->foreground_color != 0) {
          color = Rgba(src_vis->foreground_color);
        }
      }
    }

    for (std::size_t i = 1; i < route.points.size(); ++i) {
      const localroute::Point& a = route.points[i - 1];
      const localroute::Point& b = route.points[i];
      if (std::abs(a.y - b.y) <= 1e-6) {
        h_segs.push_back({cid, net, a.y, std::min(a.x, b.x),
                          std::max(a.x, b.x), color, width});
      } else if (std::abs(a.x - b.x) <= 1e-6) {
        v_segs.push_back({cid, net, a.x, std::min(a.y, b.y),
                          std::max(a.y, b.y), color, width});
      } else {
        QPen pen(color, width);
        pen.setCosmetic(true);
        pen.setCapStyle(Qt::FlatCap);
        painter.setPen(pen);
        painter.drawLine(QPointF(a.x, a.y), QPointF(b.x, b.y));
      }
    }
  }

  const bool cut_vertical = scene.interaction.crossing_vertical_under_horizontal;
  const bool use_tunnel =
      scene.interaction.cross_style == core::CrossStyle::kTunnel &&
      scene.camera.zoom() >= 0.4;
  const double inv_zoom = 1.0 / std::max(scene.camera.zoom(), 0.2);
  const double half_gap = scene.interaction.tunnel_half_gap_px * inv_zoom;
  const double fade_len = scene.interaction.tunnel_fade_length_px * inv_zoom;

  auto draw_uncut = [&](const std::vector<OrthoSeg>& segs, bool is_horiz) {
    for (const OrthoSeg& s : segs) {
      QPen pen(s.color, s.width);
      pen.setCosmetic(true);
      pen.setCapStyle(Qt::FlatCap);
      pen.setJoinStyle(Qt::MiterJoin);
      painter.setPen(pen);
      if (is_horiz) {
        painter.drawLine(QPointF(s.start, s.fixed), QPointF(s.end, s.fixed));
      } else {
        painter.drawLine(QPointF(s.fixed, s.start), QPointF(s.fixed, s.end));
      }
    }
  };

  auto draw_cut = [&](const std::vector<OrthoSeg>& cut_segs,
                      const std::vector<OrthoSeg>& cross_segs,
                      bool cut_is_vertical) {
    for (const OrthoSeg& seg : cut_segs) {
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

      QPen solid_pen(seg.color, seg.width);
      solid_pen.setCosmetic(true);
      solid_pen.setCapStyle(Qt::FlatCap);
      solid_pen.setJoinStyle(Qt::MiterJoin);
      painter.setPen(solid_pen);
      for (const auto& sp : decomp.solid_spans) {
        if (cut_is_vertical) {
          painter.drawLine(QPointF(seg.fixed, sp.first),
                           QPointF(seg.fixed, sp.second));
        } else {
          painter.drawLine(QPointF(sp.first, seg.fixed),
                           QPointF(sp.second, seg.fixed));
        }
      }

      for (const TunnelFadeSpan& f : decomp.fade_spans) {
        const QPointF p0 = cut_is_vertical ? QPointF(seg.fixed, f.start)
                                           : QPointF(f.start, seg.fixed);
        const QPointF p1 = cut_is_vertical ? QPointF(seg.fixed, f.end)
                                           : QPointF(f.end, seg.fixed);
        QColor c0 = seg.color;
        c0.setAlpha(f.alpha_start);
        QColor c1 = seg.color;
        c1.setAlpha(f.alpha_end);
        QLinearGradient grad(p0, p1);
        grad.setColorAt(0.0, c0);
        grad.setColorAt(1.0, c1);
        QPen fade_pen(QBrush(grad), seg.width);
        fade_pen.setCosmetic(true);
        fade_pen.setCapStyle(Qt::FlatCap);
        painter.setPen(fade_pen);
        painter.drawLine(p0, p1);
      }
    }
  };

  if (cut_vertical) {
    draw_uncut(h_segs, /*is_horiz=*/true);
    draw_cut(v_segs, h_segs, /*cut_is_vertical=*/true);
  } else {
    draw_uncut(v_segs, /*is_horiz=*/false);
    draw_cut(h_segs, v_segs, /*cut_is_vertical=*/false);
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
    painter.setBrush(Rgba(scene.theme.block_border));
    const double joint_r = 2.6 * inv_zoom;
    for (const localroute::Point pt : dedup_joints) {
      painter.drawEllipse(QPointF(pt.x, pt.y), joint_r, joint_r);
    }

    const double arrow_len = scene.theme.input_arrow_length_px * inv_zoom;
    const double arrow_hw = scene.theme.input_arrow_width_px * 0.5 * inv_zoom;
    for (const auto& kv : *scene.routes) {
      const core::CanvasSignalState* sig =
          scene.model ? scene.model->FindSignal(kv.first) : nullptr;
      if (sig && sig->type == core::SignalType::kPhysical) {
        continue;
      }
      const auto& pts = kv.second.points;
      if (pts.size() < 2) {
        continue;
      }
      const localroute::Point tip = pts.back();
      const localroute::Point prev = pts[pts.size() - 2];
      const double dx = tip.x - prev.x;
      const double dy = tip.y - prev.y;
      const double len = std::hypot(dx, dy);
      if (len < arrow_len * 0.5) {
        continue;
      }
      const double ux = dx / len;
      const double uy = dy / len;
      const double nx = -uy;
      const double ny = ux;
      const QPolygonF tri({
          QPointF(tip.x, tip.y),
          QPointF(tip.x - ux * arrow_len + nx * arrow_hw,
                  tip.y - uy * arrow_len + ny * arrow_hw),
          QPointF(tip.x - ux * arrow_len - nx * arrow_hw,
                  tip.y - uy * arrow_len - ny * arrow_hw),
      });
      painter.drawPolygon(tri);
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

      // Modern vs Classic drop shadow + zoom LOD gate (matches CanvasRenderer 2-pass spread).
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
        painter.setPen(Qt::NoPen);
        if (visual && visual->shadow_color != 0) {
          painter.setBrush(Rgba(visual->shadow_color));
          DrawBlockShapeOutline(painter, shape, rect.translated(2.0, 3.0));
        } else {
          const int base_alpha =
              (visual && visual->show_shadow_accent) ? 36 : 16;
          painter.setBrush(QColor(0, 0, 0, base_alpha));
          DrawBlockShapeOutline(painter, shape, rect.translated(2.0, 3.0));
          painter.setBrush(QColor(0, 0, 0, base_alpha + 10));
          DrawBlockShapeOutline(painter, shape, rect.translated(1.0, 1.5));
        }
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
      const bool multi_domain =
          is_phys && scene.physical_domains_color_enabled &&
          (!visual || visual->foreground_color == 0) &&
          visual->domain != core::PhysicalDomain::kNone &&
          visual->secondary_domain != core::PhysicalDomain::kNone &&
          visual->secondary_domain != visual->domain;
      if (multi_domain) {
        painter.setPen(Qt::NoPen);
        painter.setBrush(fill);
        DrawBlockShapeOutline(painter, shape, rect);
        const double mid_x = rect.center().x();
        painter.save();
        painter.setClipRect(QRectF(rect.left() - 2.0, rect.top() - 2.0,
                                   mid_x - rect.left() + 2.0,
                                   rect.height() + 4.0));
        painter.setPen(QPen(DomainColor(visual->domain, true, scene.theme), 1.4));
        painter.setBrush(Qt::NoBrush);
        DrawBlockShapeOutline(painter, shape, rect);
        painter.restore();

        painter.save();
        painter.setClipRect(QRectF(mid_x, rect.top() - 2.0,
                                   rect.right() - mid_x + 2.0,
                                   rect.height() + 4.0));
        painter.setPen(QPen(
            DomainColor(visual->secondary_domain, true, scene.theme), 1.4));
        painter.setBrush(Qt::NoBrush);
        DrawBlockShapeOutline(painter, shape, rect);
        painter.restore();
      } else if (is_busbar) {
        painter.save();
        DrawBusbarShape(painter, rect, visual, scene.theme, false);
        painter.restore();
      } else if (borderless_power) {
        // Borderless IEEE/IEC power-grid symbols paint their own stroke/fill.
      } else if (shape == core::BlockShape::kNarrowBar) {
        const bool is_bus_bar =
            visual && (visual->kind == core::BlockKind::kBusCreator ||
                       visual->kind == core::BlockKind::kBusSelector);
        const QColor bar_accent =
            (visual && visual->foreground_color != 0)
                ? Rgba(visual->foreground_color)
                : (is_bus_bar ? Rgba(scene.theme.reference) : border);
        if (is_bus_bar) {
          const double bar_w = scene.theme.mux_bar_world_width_px + 2.0;
          const QRectF bar(rect.center().x() - bar_w * 0.5, rect.top(), bar_w,
                           rect.height());
          const QColor bar_fill = (visual && visual->fill_color != 0)
                                      ? Rgba(visual->fill_color)
                                      : QColor(239, 246, 255);
          painter.setPen(QPen(bar_accent, 1.5, Qt::SolidLine, Qt::SquareCap,
                              Qt::MiterJoin));
          painter.setBrush(bar_fill);
          painter.drawRect(bar);
          painter.setPen(QPen(bar_accent, 1.0, Qt::SolidLine, Qt::FlatCap));
          painter.drawLine(QPointF(bar.center().x(), bar.top() + 2.5),
                           QPointF(bar.center().x(), bar.bottom() - 2.5));
        } else {
          const double bar_w = scene.theme.mux_bar_world_width_px;
          const QRectF bar(rect.center().x() - bar_w * 0.5, rect.top(), bar_w,
                           rect.height());
          painter.setPen(Qt::NoPen);
          painter.setBrush(bar_accent);
          painter.drawRect(bar);
        }
      } else {
        painter.setPen(QPen(border, 1.0));
        painter.setBrush(QBrush(fill));
        DrawBlockShapeOutline(painter, shape, rect);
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
        QFont face_font = painter.font();
        face_font.setPointSize(std::max(6, visual->font_size));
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
          DrawBlockVectorSymbol(painter, *visual, rect, border, face_font,
                                is_obstacle, scene.theme);
        } else if (!visual->main_parameter.empty()) {
          const QString text = FormatBlockFaceParameter(
              *visual, face_font, std::max(0.0, rect.width() - 8.0));
          painter.setPen(Rgba(scene.theme.block_border));
          painter.drawText(rect.adjusted(2.0, 1.0, -2.0, -1.0),
                           Qt::AlignCenter, text);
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
              painter.save();
              QPen stem_pen(bus_col, 1.5, Qt::SolidLine, Qt::FlatCap);
              stem_pen.setCosmetic(true);
              painter.setPen(stem_pen);
              painter.drawLine(QPointF(px, py), center_pt);
              painter.setPen(Qt::NoPen);
              painter.setBrush(bus_col);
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

      if (scene.model && visual &&
          scene.model->BlockShouldShowName(
              block.id, block.id == scene.hovered_block_id,
              scene.selection && scene.selection->IsBlockSelected(block.id)) &&
          zoom >= 0.35) {
        const QRectF name_rect(rect.left() - 24.0, rect.bottom() + 4.0,
                               rect.width() + 48.0, 18.0);
        painter.setPen(Rgba(scene.theme.block_border));
        painter.drawText(
            name_rect, Qt::AlignHCenter | Qt::AlignTop,
            QString::fromUtf8(visual->name.data(),
                              static_cast<int>(visual->name.size())));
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
  for (localroute::Id id : scene.selection->selected_blocks()) {
    const auto bit = scene.blocks->find(id);
    if (bit == scene.blocks->end()) {
      continue;
    }
    const QRectF sr = scene.camera.WorldToScreen(bit->second.rect);
    const bool is_ref = (id == scene.selection->reference_block_id());
    const QColor col = is_ref ? Rgba(scene.theme.reference)
                              : Rgba(scene.theme.selection);
    QPen pen(col, is_ref ? 2.0 : 1.5);
    pen.setCosmetic(true);
    painter.setPen(pen);
    painter.setBrush(Qt::NoBrush);
    painter.drawRect(sr.adjusted(-3.0, -3.0, 3.0, 3.0));
  }
}

}  // namespace canvas::render
