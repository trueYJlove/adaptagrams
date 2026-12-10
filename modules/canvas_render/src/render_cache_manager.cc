// Implements RenderCacheManager DPR invalidation and cached pixmap lookup.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#include "canvas/render/render_cache_manager.h"

#include <QPainter>
#include <algorithm>
#include <cmath>

namespace canvas::render {
namespace {

QImage BuildPreviewImage(const core::CanvasBlockState& state, double dpr,
                         const core::ThemeConfig& theme) {
  const double safe_dpr = std::max(1.0, dpr);
  QImage img(static_cast<int>(std::ceil(112.0 * safe_dpr)),
             static_cast<int>(std::ceil(64.0 * safe_dpr)),
             QImage::Format_ARGB32_Premultiplied);
  img.setDevicePixelRatio(safe_dpr);
  img.fill(Qt::transparent);

  QPainter painter(&img);
  painter.setRenderHint(QPainter::Antialiasing, true);
  if (!state.content_preview_wires.empty()) {
    painter.setPen(QPen(QColor(80, 90, 105), 1.0));
    for (const auto& w : state.content_preview_wires) {
      painter.drawLine(QPointF(w.first.x * 112.0, w.first.y * 64.0),
                       QPointF(w.second.x * 112.0, w.second.y * 64.0));
    }
  } else {
    painter.setPen(QPen(QColor(90, 100, 115), 1.0));
    painter.drawLine(QPointF(6.0, 32.0), QPointF(106.0, 32.0));
  }
  painter.setPen(
      QPen(QColor::fromRgba(static_cast<QRgb>(theme.block_border)), 1.0));
  painter.setBrush(
      QColor::fromRgba(static_cast<QRgb>(theme.block_fill)));
  if (state.content_preview.empty()) {
    painter.drawRect(QRectF(20.0, 18.0, 24.0, 28.0));
    painter.drawRect(QRectF(68.0, 18.0, 24.0, 28.0));
  } else {
    for (const core::PreviewBlock& node : state.content_preview) {
      painter.drawRect(QRectF(node.x * 112.0, node.y * 64.0,
                              std::max(4.0, node.width * 112.0),
                              std::max(4.0, node.height * 64.0)));
    }
  }
  return img;
}

}  // namespace

RenderCacheManager::RenderCacheManager(std::size_t max_entries)
    : max_entries_(std::max<std::size_t>(1, max_entries)) {}

void RenderCacheManager::SetDpr(double dpr) {
  const double safe = std::max(1.0, dpr);
  if (std::abs(safe - dpr_) > 1e-4) {
    dpr_ = safe;
    InvalidateAll();
  }
}

void RenderCacheManager::InvalidateAll() {
  ++cache_version_;
  lru_.clear();
  cache_.clear();
}

const QImage& RenderCacheManager::GetOrBuildPreview(
    localroute::Id block_id, const core::CanvasBlockState& state,
    const core::ThemeConfig& theme) {
  const auto it = cache_.find(block_id);
  if (it != cache_.end() && it->second->version == cache_version_ &&
      std::abs(it->second->dpr - dpr_) <= 1e-4) {
    lru_.splice(lru_.begin(), lru_, it->second);
    return it->second->image;
  }

  if (it != cache_.end()) {
    lru_.erase(it->second);
    cache_.erase(it);
  }
  while (lru_.size() >= max_entries_) {
    cache_.erase(lru_.back().block_id);
    lru_.pop_back();
  }

  Entry entry{block_id, cache_version_, dpr_,
              BuildPreviewImage(state, dpr_, theme)};
  lru_.push_front(std::move(entry));
  cache_.emplace(block_id, lru_.begin());
  return lru_.front().image;
}

}  // namespace canvas::render
