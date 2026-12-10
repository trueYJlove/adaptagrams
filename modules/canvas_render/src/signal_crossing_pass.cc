// Implements SignalAndCrossingPass for wires, junctions, arrows, and tunnels.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#include <QBrush>
#include <QColor>
#include <QFont>
#include <QFontMetricsF>
#include <QLinearGradient>
#include <QPainter>
#include <QPen>
#include <QPointF>
#include <QPolygonF>
#include <QRectF>
#include <QString>
#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "canvas/core/canvas_geometry_core.h"
#include "canvas/render/render_passes.h"
#include "canvas/render/tunnel_crossing_math.h"
#include "render_passes_internal.h"

namespace canvas::render {
namespace {

using detail::ApplyCameraTransform;
using detail::DomainColor;
using detail::Rgba;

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

}  // namespace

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
      !scene.selection || (scene.selection->selected_blocks().empty() &&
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
    const bool trim_last = has_arrow && draw_arrows_in_pass &&
                           last_j < pts.size() && last_len > 1e-6;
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
        h_segs.push_back({cid, net, a.y, std::min(a.x, b.x), std::max(a.x, b.x),
                          core_color, core_width, selected, is_ref, flat_caps,
                          is_physical});
      } else if (std::abs(a.x - b.x) <= 1e-6) {
        v_segs.push_back({cid, net, a.x, std::min(a.y, b.y), std::max(a.y, b.y),
                          core_color, core_width, selected, is_ref, flat_caps,
                          is_physical});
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
      *out_color = DomainColor(
          sig->domain, scene.physical_domains_color_enabled, scene.theme);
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

  const bool cut_vertical =
      scene.interaction.crossing_vertical_under_horizontal;
  const bool use_tunnel =
      scene.interaction.cross_style == core::CrossStyle::kTunnel &&
      scene.camera.zoom() >= 0.4;
  const double inv_zoom = 1.0 / std::max(scene.camera.zoom(), 0.2);
  const double half_gap = scene.interaction.tunnel_half_gap_px * inv_zoom;
  const double fade_len = scene.interaction.tunnel_fade_length_px * inv_zoom;
  const QColor sel_col = Rgba(scene.theme.selection);

  const double world_inv_zoom = 1.0 / std::max(scene.camera.zoom(), 0.05);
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
        const double w = halo_pass ? ComputeSelectedPhysicalWireHaloWidthPx(
                                         scene.camera.zoom(), s.is_ref)
                                   : s.width;
        draw_world_aa_seg(pa, pb, col, w, s.flat_caps);
        continue;
      }
      const double w = halo_pass
                           ? static_cast<double>(ComputeSelectedWireHaloWidthPx(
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
                      bool cut_is_vertical, bool draw_selected, bool halo_pass,
                      bool ref_only) {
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
              seg.fixed > cross.start + 1e-3 && seg.fixed < cross.end - 1e-3) {
            scratch.crossing_coords.push_back(cross.fixed);
          }
        }
      }

      // Split under-passing segments at non-equipotential crossings into solid
      // spans plus linear alpha-fade ramps so orthogonal crossings read
      // cleanly.
      const TunnelDecomposition decomp = ComputeTunnelCrossings(
          seg.start, seg.end, scratch.crossing_coords, half_gap, fade_len);

      const QColor col = halo_pass ? sel_col : seg.color;
      const double w =
          halo_pass ? (seg.is_physical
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
          const int ix =
              static_cast<int>(std::lround((sp0.x() + sp1.x()) * 0.5));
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
          const int iy =
              static_cast<int>(std::lround((sp0.y() + sp1.y()) * 0.5));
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
          halo_pass ? (d.is_physical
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
        QPointF(tip.x - ux * len_w + nx * hw_w, tip.y - uy * len_w + ny * hw_w),
        QPointF(tip.x - ux * len_w - nx * hw_w, tip.y - uy * len_w - ny * hw_w),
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

  // Unselected arrowheads before Selected Pass 1 so selected halos stay cleanly
  // on top.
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

  // Solder joints at shared equipotential/source branches and 8.0 x 8.8 input
  // arrows.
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
      const std::size_t o_idx =
          (in_idx == v_idx + 1) ? (v_idx - 1) : (v_idx + 1);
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
      const std::size_t o_idx =
          (in_idx == v_idx + 1) ? (v_idx - 1) : (v_idx + 1);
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
                const unsigned dl1 =
                    out_dir_h(wgs[i], h1, ox0, localroute::kLeft);
                const unsigned dl2 =
                    out_dir_h(wgs[j], h2, ox0, localroute::kLeft);
                if (dl1 && dl2 && dl1 != dl2) push_j({ox0, my});
                const unsigned dr1 =
                    out_dir_h(wgs[i], h1, ox1, localroute::kRight);
                const unsigned dr2 =
                    out_dir_h(wgs[j], h2, ox1, localroute::kRight);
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
                const unsigned du1 =
                    out_dir_v(wgs[i], v1, oy0, localroute::kUp);
                const unsigned du2 =
                    out_dir_v(wgs[j], v2, oy0, localroute::kUp);
                if (du1 && du2 && du1 != du2) push_j({mx, oy0});
                const unsigned dd1 =
                    out_dir_v(wgs[i], v1, oy1, localroute::kDown);
                const unsigned dd2 =
                    out_dir_v(wgs[j], v2, oy1, localroute::kDown);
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
    painter.setBrush(ApplyBlockBorderZoomFade(Rgba(scene.theme.block_border),
                                              scene.camera.zoom()));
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
          const double bx =
              dp.is_vertical ? (sp.x() + 4.0) : (sp.x() - pw * 0.5);
          const double by =
              dp.is_vertical ? (sp.y() - kPh * 0.5)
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

}  // namespace canvas::render
