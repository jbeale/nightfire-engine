#pragma once

#include <vector>

#include "assets/carp_file.hpp"
#include "core/math.hpp"

namespace nf::driving {

// One continuous run of road segments carrying the same route tag, with the speed recorded on each segment.
//
// A road segment (`rs`) joins two `rn` nodes (word +12: low half, high half). Segments with flag 0x8 (+80)
// carry a route tag (byte +90) and a recorded speed (+76). A tag's segments fall into separate runs (a quay,
// a street, a ramp), so each run is its own route; an AI command's route byte means the run of that tag
// nearest the car.
struct TaggedRoute {
    int id = 0;
    std::vector<Vec3> points;
    std::vector<float> distances, speeds;   // distance at each point; speed of the segment after it
    float length() const { return distances.back(); }
    Vec3 point(float along) const;
    float speed(float along) const;
    // The distance along the route nearest `p`; `side` is how far right of it `p` lies, `off` how far away.
    float project(const Vec3& p, float* side = nullptr, float* off = nullptr) const;
};

// `nodes` are the track's `rn` positions in index order (MissionData::route).
std::vector<TaggedRoute> load_tagged_routes(const CarpFile& carp, const std::vector<Vec3>& nodes);

}  // namespace nf::driving
