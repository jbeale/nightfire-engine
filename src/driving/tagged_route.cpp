#include "driving/tagged_route.hpp"

#include <algorithm>
#include <cmath>
#include <map>

namespace nf::driving {
namespace {

Vec3 flat(const Vec3& value) { return {value[0], 0, value[2]}; }

Vec3 unit(const Vec3& value, const Vec3& otherwise = {0, 0, 1}) {
    const float magnitude = length(value);
    return magnitude > 0.0001f ? value * (1.0f / magnitude) : otherwise;
}

}  // namespace

Vec3 TaggedRoute::point(float along) const {
    const auto upper = std::ranges::upper_bound(distances, along);
    const auto k = std::clamp<std::size_t>(std::size_t(upper - distances.begin()), 1, points.size() - 1);
    const float ratio = std::clamp((along - distances[k - 1]) / (distances[k] - distances[k - 1]), 0.0f, 1.0f);
    return points[k - 1] + (points[k] - points[k - 1]) * ratio;
}

float TaggedRoute::speed(float along) const {
    const auto upper = std::ranges::upper_bound(distances, along);
    return speeds[std::clamp<std::size_t>(std::size_t(upper - distances.begin()), 1, points.size() - 1) - 1];
}

float TaggedRoute::project(const Vec3& p, float* side, float* off) const {
    float best = 1e30f, along = 0, right = 0;
    for (std::size_t i = 0; i + 1 < points.size(); ++i) {
        const Vec3 span = points[i + 1] - points[i];
        const float t = std::clamp(dot(p - points[i], span) / dot(span, span), 0.0f, 1.0f);
        const Vec3 away = p - (points[i] + span * t);
        // Height counts double: the upper street runs beside the quay.
        const float d = away[0] * away[0] + 4.0f * away[1] * away[1] + away[2] * away[2];
        if (d >= best) continue;
        best = d;
        along = distances[i] + (distances[i + 1] - distances[i]) * t;
        const Vec3 forward = unit(flat(span));
        right = dot(flat(away), Vec3{forward[2], 0, -forward[0]});
    }
    if (side) *side = right;
    if (off) *off = std::sqrt(best);
    return along;
}

std::vector<TaggedRoute> load_tagged_routes(const CarpFile& carp, const std::vector<Vec3>& nodes) {
    std::vector<TaggedRoute> routes;
    struct Segment { std::size_t a, b; float speed; };
    std::map<int, std::vector<Segment>> tagged;
    for (const CarpEntry* entry : carp.find("rs")) {
        const Bytes bytes = carp.payload(*entry, entry->size ? entry->size : 100);
        if (bytes.size() < 92 || !(load<std::uint32_t>(bytes, 80) & 8)) continue;
        const auto ends = load<std::uint32_t>(bytes, 12);
        const std::size_t from = ends & 0xffff, to = ends >> 16;
        if (from < nodes.size() && to < nodes.size())
            tagged[load<std::uint8_t>(bytes, 90)].push_back({from, to, load<float>(bytes, 76)});
    }
    for (const auto& [id, segments] : tagged) {
        std::map<std::size_t, const Segment*> leaving;
        std::vector<bool> entered(nodes.size(), false);
        for (const Segment& segment : segments) leaving[segment.a] = &segment, entered[segment.b] = true;
        for (const Segment& first : segments) {
            if (entered[first.a]) continue;
            TaggedRoute route;
            route.id = id;
            route.points.push_back(nodes[first.a]);
            route.distances.push_back(0);
            for (const Segment* at = &first; at && route.points.size() <= segments.size();) {
                const float step = length(nodes[at->b] - route.points.back());
                if (step > 0.01f) {
                    route.points.push_back(nodes[at->b]);
                    route.distances.push_back(route.distances.back() + step);
                    route.speeds.push_back(at->speed);
                }
                const auto next = leaving.find(at->b);
                at = next == leaving.end() ? nullptr : next->second;
            }
            if (route.points.size() >= 2) routes.push_back(std::move(route));
        }
    }
    return routes;
}

}  // namespace nf::driving
