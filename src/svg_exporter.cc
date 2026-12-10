// Diagnostic SVG viewport exporter for blocks, pins, routes, and highlighted
// connectors using locale-independent formatting.
// See docs/guide/05_routing_astar_solver.md

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <locale>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_utils.h"
#include "localroute/local_orthogonal_router.h"

namespace localroute {
namespace {

void CheckBox(Rect a) {
  if (!(a.l < a.r && a.t < a.b &&
        std::max({std::abs(a.l), std::abs(a.r), std::abs(a.t),
                  std::abs(a.b)}) <= 1e7)) {
    throw std::invalid_argument("invalid block rectangle");
  }
}

}  // namespace

void LocalOrthogonalRouter::ExportRegionToSvg(
    const std::string& path, Rect viewport,
    const std::vector<Id>& highlight) const {
  CheckBox(viewport);
  std::ofstream f(std::filesystem::u8path(path));
  f.exceptions(std::ios::badbit | std::ios::failbit);
  f.imbue(std::locale::classic());
  f.precision(15);
  f << "<svg xmlns='http://www.w3.org/2000/svg' viewBox='" << viewport.l << ' '
    << viewport.t << ' ' << viewport.r - viewport.l << ' '
    << viewport.b - viewport.t << "'>\n";
  for (Id id : index_.Query(viewport)) {
    const auto& b = blocks_.at(id);
    const Rect r = b.rect;
    f << "<rect x='" << r.l << "' y='" << r.t << "' width='" << r.r - r.l
      << "' height='" << r.b - r.t << "' fill='lightgray'/>\n";
    for (const auto& pin : b.pins) {
      const Point p = PinPosition(r, pin);
      f << "<circle cx='" << p.x << "' cy='" << p.y << "' r='3'/>\n";
    }
  }
  const std::set<Id> hi(highlight.begin(), highlight.end());
  std::vector<Id> route_ids;
  route_ids.reserve(routes_.size());
  for (const auto& entry : routes_) {
    route_ids.push_back(entry.first);
  }
  std::sort(route_ids.begin(), route_ids.end());
  for (Id rid : route_ids) {
    const auto& entry = *routes_.find(rid);
    const auto p = entry.second.status == Status::kPending
                       ? Preview(entry.first)
                       : entry.second.points;
    bool visible = false;
    for (size_t i = 1; i < p.size(); ++i) {
      visible |= Box(p[i - 1], p[i]).Intersects(viewport);
    }
    if (!visible) {
      continue;
    }
    f << "<polyline data-id='" << entry.first << "' fill='none' stroke='"
      << (entry.second.status != Status::kValid ? "red"
          : hi.count(entry.first)               ? "blue"
                                                : "#667")
      << (entry.second.status == Status::kPending ? "' stroke-dasharray='4 3"
                                                  : "")
      << "' points='";
    for (const Point pt : p) {
      f << pt.x << ',' << pt.y << ' ';
    }
    f << "'/>\n";
  }
  f << "</svg>\n";
}

}  // namespace localroute
