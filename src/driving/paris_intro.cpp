#include "driving/paris_intro.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <map>
#include <string>
#include <string_view>

#include "driving/event_names.hpp"
#include "driving/track_collision.hpp"
#include "driving/vehicle_params.hpp"

namespace nf::driving {
namespace {

// The AI elements the ride uses: Dominique's car on the quay (23) and at the building site (8) and in the
// street (9), the bomb van (10), the courier truck (14) and the pursuers.
constexpr std::array kRideElements{3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 14, 16, 17, 23};
constexpr int kDominiqueQuay = 23, kDominiqueSite = 8;
constexpr int kStartTrigger = 685;          // el#686: the player onto path_Helicopter02
constexpr float kChassis = 0.73f;           // a car's origin above the road
constexpr Vec3 kDoor{-1.15f, 0.35f, 0.2f};  // the rifle's place in the helicopter
constexpr std::uint32_t kBlow = 0x574f4c42, kEmpt = 0x54504d45;   // "BLOW" == "OUT", "EMPT" == 'Y'
constexpr float kWideFov = 0.80f, kScopeFov = 0.12f;   // the scope's field of view is the port's
// One rifle shot. Not read from the weapon table: it has to kill a gunman (10 to 49 points) and the weak car
// the script waits to see destroyed (element 17, 49 points) and leave a 99-point car running.
constexpr float kRifleDamage = 50.0f;
constexpr Vec3 kGunmanSeat{0, 0.52f, -0.1f};   // where the gunman's figure is set in his car
constexpr float kGunmanChest = 0.35f;          // his chest above that, as the figure is drawn

Vec3 position(const Mat4& pose) { return {pose[12], pose[13], pose[14]}; }

Vec3 unit(const Vec3& value, const Vec3& otherwise = {0, 0, 1}) {
    const float magnitude = length(value);
    return magnitude > 0.0001f ? value * (1.0f / magnitude) : otherwise;
}

Vec3 flat(const Vec3& value) { return {value[0], 0, value[2]}; }

// CARP scene tracks drive along local +X. Assembled vehicle meshes face local +Z.
Mat4 body_pose(const Mat4& path) {
    return {-path[8], -path[9], -path[10], 0, path[4], path[5], path[6], 0,
            path[0], path[1], path[2], 0, path[12], path[13], path[14], 1};
}

// A car at `pos` facing `forward`, which may slope.
Mat4 road_car(const Vec3& pos, const Vec3& forward) {
    const Vec3 right = unit({forward[2], 0, -forward[0]}, {1, 0, 0});
    const Vec3 up = cross(forward, right);
    return {right[0], right[1], right[2], 0, up[0], up[1], up[2], 0,
            forward[0], forward[1], forward[2], 0, pos[0], pos[1], pos[2], 1};
}

CameraPose path_camera(const Mat4& pose) {
    const Vec3 eye = position(pose);
    return {.eye = eye, .target = eye + Vec3{pose[0], pose[1], pose[2]}, .up = {pose[4], pose[5], pose[6]}, .fovy = 0.79f};
}

// The index a `{Cams}::<offset>` reference names.
int record_index(const std::string& text, int stride) {
    const auto at = text.rfind("::");
    return at == std::string::npos ? -1 : int(std::strtoul(text.c_str() + at + 2, nullptr, 10)) / stride;
}

}  // namespace

Vec3 ParisIntro::Route::point(float along) const {
    const auto upper = std::ranges::upper_bound(distances, along);
    const auto k = std::clamp<std::size_t>(std::size_t(upper - distances.begin()), 1, points.size() - 1);
    const float ratio = std::clamp((along - distances[k - 1]) / (distances[k] - distances[k - 1]), 0.0f, 1.0f);
    return points[k - 1] + (points[k] - points[k - 1]) * ratio;
}

float ParisIntro::Route::speed(float along) const {
    const auto upper = std::ranges::upper_bound(distances, along);
    return speeds[std::clamp<std::size_t>(std::size_t(upper - distances.begin()), 1, points.size() - 1) - 1];
}

float ParisIntro::Route::project(const Vec3& p, float* side, float* off) const {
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

ParisIntro::ParisIntro(const CarpFile& carp, const MissionData& data, const TrackCollision& collision, Vec3 front_wheel,
                       int difficulty)
    : script_(carp), scene_(carp, [](const AiElement&) { return false; }), collision_(collision),
      front_wheel_(front_wheel) {
    // The roads the cars drive. A road segment (`rs`) joins two `rn` nodes (word +12: low half, high half),
    // which `data.route` holds in order; segments with flag 0x8 (+80) carry a route tag (byte +90) and the
    // speed recorded for them (+76). A tag's segments fall into separate runs (the quay, the street down to
    // the building site, the site's ramp), so each run is kept as its own route.
    {
        struct Segment { std::size_t a, b; float speed; };
        std::map<int, std::vector<Segment>> tagged;
        for (const CarpEntry* entry : carp.find("rs")) {
            const Bytes bytes = carp.payload(*entry, entry->size ? entry->size : 100);
            if (bytes.size() < 92 || !(load<std::uint32_t>(bytes, 80) & 8)) continue;
            const auto nodes = load<std::uint32_t>(bytes, 12);
            const std::size_t from = nodes & 0xffff, to = nodes >> 16;
            if (from < data.route.size() && to < data.route.size())
                tagged[load<std::uint8_t>(bytes, 90)].push_back({from, to, load<float>(bytes, 76)});
        }
        for (const auto& [id, segments] : tagged) {
            std::map<std::size_t, const Segment*> leaving;
            std::vector<bool> entered(data.route.size(), false);
            for (const Segment& segment : segments) leaving[segment.a] = &segment, entered[segment.b] = true;
            for (const Segment& first : segments) {
                if (entered[first.a]) continue;
                Route route;
                route.id = id;
                route.points.push_back(data.route[first.a]);
                route.distances.push_back(0);
                for (const Segment* at = &first; at && route.points.size() <= segments.size();) {
                    const float step = length(data.route[at->b] - route.points.back());
                    if (step > 0.01f) {
                        route.points.push_back(data.route[at->b]);
                        route.distances.push_back(route.distances.back() + step);
                        route.speeds.push_back(at->speed);
                    }
                    const auto next = leaving.find(at->b);
                    at = next == leaving.end() ? nullptr : next->second;
                }
                if (route.points.size() >= 2) routes_.push_back(std::move(route));
            }
        }
        if (routes_.empty()) throw FormatError("Paris ride roads missing");
    }

    for (const CarpEntry* entry : carp.find("Cams")) {
        const Bytes bytes = carp.payload(*entry, entry->size);
        for (std::size_t k = 0; k + 64 <= bytes.size(); k += 64) {
            const auto row = [&](std::size_t r) {
                return Vec3{load<float>(bytes, k + r * 16), load<float>(bytes, k + r * 16 + 4), load<float>(bytes, k + r * 16 + 8)};
            };
            cameras_.push_back({.eye = row(3), .target = row(3) + row(2), .up = row(1), .fovy = 0.79f});
        }
    }

    for (const int index : kRideElements) {
        const AiElement* element = scene_.ai().element(index);
        if (!element) throw FormatError("Paris ride vehicle missing");
        Car car;
        car.element = index;
        // A gunman rides at a window (seat 3) or the sunroof (seat 4); Dominique's car lists its driver.
        car.crew = !element->crew.empty() && (element->crew.front().seat == 3 || element->crew.front().seat == 4);
        car.health = element->health > 0 ? element->health : 100.0f;
        car.crew_health = car.crew ? element->crew.front().health : 0.0f;
        car.pose = road_car(element->position + Vec3{0, kChassis, 0}, unit(flat(element->forward)));
        cars_.push_back(car);
        actors_.push_back({.roster_slot = index});
    }
    script_.set_difficulty(std::clamp(difficulty, 0, 2));
    // Programmer event 24: the guided first play, in which the script locks the rifle on each target in turn.
    script_.raise_programmer_event(24);
    helicopter_ = identity();
    if (const ScenePath* flight = scene_.spline(scene_.spline_index("path_Helicopter02")))
        helicopter_ = body_pose(flight->pose(0));
    view_dir_ = unit(flat({helicopter_[8], 0, helicopter_[10]}));
    view();
}

ParisIntro::Car* ParisIntro::car(int element) {
    const auto it = std::ranges::find(cars_, element, &Car::element);
    return it == cars_.end() ? nullptr : &*it;
}

const ParisIntro::Car* ParisIntro::car(int element) const {
    const auto it = std::ranges::find(cars_, element, &Car::element);
    return it == cars_.end() ? nullptr : &*it;
}

const char* ParisIntro::instruction() const {
    return aiming() && lock_trigger_ >= 0 ? "Shoot the chain" : "";
}

std::optional<Vec3> ParisIntro::chain_target() const {
    if (!aiming() || lock_trigger_ < 0 || std::size_t(lock_trigger_) >= script_.triggers().size()) return std::nullopt;
    return script_.triggers()[std::size_t(lock_trigger_)].pos;
}

// The route with tag `id` that passes nearest the car; with no such route near (or tag 0) the nearest of any.
void ParisIntro::join_route(Car& car, int id) {
    const auto nearest = [&](bool tagged, float reach) {
        int found = -1;
        float best = reach;
        for (std::size_t i = 0; i < routes_.size(); ++i) {
            if (tagged && routes_[i].id != id) continue;
            float off = 0;
            routes_[i].project(position(car.pose), nullptr, &off);
            if (off < best) best = off, found = int(i);
        }
        return found;
    };
    int found = id > 0 ? nearest(true, 45.0f) : -1;
    if (found < 0 && car.route >= 0) return;   // stays on the road it has
    if (found < 0) found = nearest(false, 30.0f);
    if (found < 0 || found == car.route) return;
    car.route = found;
    car.along = routes_[std::size_t(found)].project(position(car.pose), &car.lane);
}

// Sets the car down on its route: on the road under it, pitched with the slope.
void ParisIntro::place(Car& car) {
    if (car.route < 0) return;
    const Route& route = routes_[std::size_t(car.route)];
    car.along = std::clamp(car.along, 0.0f, route.length());
    const Vec3 heading = unit(flat(route.point(car.along + 2.5f) - route.point(car.along - 2.5f)),
                              {car.pose[8], 0, car.pose[10]});
    const Vec3 right{heading[2], 0, -heading[0]};
    const Vec3 centre = route.point(car.along);
    // Route nodes sit a chassis height above the road. The road under each axle gives height and pitch;
    // where the lane offset would leave the deck (the quay is narrow against the canal) the car closes in.
    const auto road_under = [&](const Vec3& p, float& height) {
        GroundHit ground;
        if (!collision_.ground_below(p + Vec3{0, 1.8f, 0}, ground) || ground.surface == Surface::Water ||
            std::abs(ground.point[1] + kChassis - p[1]) > 1.6f) return false;
        height = ground.point[1];
        return true;
    };
    for (const float width : {1.0f, 0.5f, 0.0f}) {
        const Vec3 p = centre + right * (car.lane * width);
        float front = 0, back = 0;
        if (!road_under(p + heading * 1.4f, front) || !road_under(p - heading * 1.4f, back)) continue;
        car.pose = road_car({p[0], (front + back) * 0.5f + kChassis, p[2]}, unit(heading * 2.8f + Vec3{0, front - back, 0}));
        return;
    }
    car.pose = road_car(centre, heading);
}

// An AICo command for a car: its navigation (4 a tagged route, 2 and 3 pursuit, 5 a spline, 1 stop), attack
// mode, speed limit, minimum distance and speed scaler. The teleport byte sets the car down at the command's
// own place first. `target` is the element the event names, -1 for the player.
void ParisIntro::command(Car& car, int index, int target) {
    const AiCommand* order = scene_.ai().command(index);
    if (!order) return;
    if (order->teleport) {
        car.pose = road_car(order->target + Vec3{0, kChassis, 0}, unit(flat(order->forward)));
        car.route = -1;
        car.speed = 0;
    }
    car.attack = order->attack;
    car.limit = order->speed_limit;
    car.min_distance = order->min_distance;
    car.scaler = order->speed_scaler;
    car.target = target;
    switch (order->navigate) {
    case 5:
        if (scene_.spline(order->spline)) {
            car.mode = Car::Mode::Spline;
            car.spline = order->spline;
            car.spline_time = 0;
            car.route = -1;
        }
        break;
    case 4:
        car.mode = order->speed_limit > 0 ? Car::Mode::Road : Car::Mode::Hold;
        join_route(car, order->route);
        break;
    case 2:
    case 3:
        car.mode = Car::Mode::Pursue;
        join_route(car, 0);
        break;
    case 1:
        car.mode = Car::Mode::Hold;
        break;
    default:
        break;
    }
    if (order->teleport) place(car);
    if (order->start_speed > 0 && car.mode != Car::Mode::Hold) car.speed = order->start_speed;
}

// The speed a car's attack mode asks for (AIGroundVehicle::DoAttackMode, 0x12e808), for a car on a route.
//
// Mode 15 drives the speed recorded on the road, banded to its target: faster than the target (1.1) while the
// target is ahead or inside the minimum distance, 0.85 out to twice that, 0.75 of the road's speed beyond.
// Mode 14 paces the target (its speed times the scaler, or 0.8 once ahead of it). Mode 13 pursues: full
// speed while far, 0.8 of the target's speed once inside the minimum distance behind it. The target is the
// element the command names, the player (the helicopter) when it names none; a pursuit that names none is
// taken to be after Dominique.
//
// Two things here are the port's. The distance to the helicopter is measured along the road, since the
// helicopter flies well to one side of it. And the command's speed limit is not applied to a car banded to
// the helicopter: the limits (19, 20) are below the speeds recorded on the quay (20, and 30 where the script
// opens the helicopter's throttle), and held to them the cars fall far behind the helicopter and out of the
// view the script sets.
float ParisIntro::wanted_speed(const Car& car) const {
    if (car.dead || car.mode == Car::Mode::Hold || car.route < 0) return 0;
    const Route& route = routes_[std::size_t(car.route)];
    if (car.along >= route.length() - 0.5f) return 0;
    const Vec3 at = position(car.pose), heading = unit(flat({car.pose[8], 0, car.pose[10]}));
    const float base = route.speed(car.along), reach = car.min_distance;
    const Car* prey = nullptr;
    if (car.mode == Car::Mode::Pursue || car.target >= 0) {
        prey = this->car(car.target >= 0 ? car.target : kDominiqueQuay);
        if (prey && !prey->active && car.target < 0) prey = this->car(kDominiqueSite);
        if (prey && !prey->active) prey = nullptr;
    }
    const bool player = !prey && car.mode == Car::Mode::Road;
    float target_speed = car.speed, distance = 0;
    bool ahead = true;
    if (prey && prey != &car) {
        const Vec3 to = flat(position(prey->pose) - at);
        target_speed = prey->speed;
        distance = length(to);
        ahead = dot(heading, to) >= 0;
    } else if (player) {
        const float lead = dot(heading, flat(position(helicopter_) - at));   // the helicopter's lead on the car
        target_speed = helicopter_speed_;
        distance = std::abs(lead);
        ahead = lead >= 0;
    }
    float want = car.limit;
    if (car.mode == Car::Mode::Pursue) {
        if (!prey) return 0;
        if (distance < reach) want = ahead ? 0.8f * target_speed : std::max(30.0f, target_speed * car.scaler);
        else want = std::max(30.0f, target_speed * std::min(car.scaler, 0.75f * distance / std::max(reach, 1.0f))) *
                    (distance > 2.0f * reach ? car.scaler : 1.0f);
        want = std::min(want, car.limit);
    } else if (car.attack == 15) {
        want = distance < reach || ahead ? std::max(base, 1.1f * target_speed)
             : distance >= 2.0f * reach ? 0.75f * base : std::max(0.85f * base, 0.85f * target_speed);
        if (!player) want = std::min(want, car.limit);
    } else if (car.attack == 14) {
        want = std::max(10.0f, distance < reach || ahead ? target_speed * car.scaler : 0.8f * target_speed);
        if (!player) want = std::min(want, car.limit);
    }
    return want;
}

void ParisIntro::move(Car& car, float dt) {
    const Vec3 before = position(car.pose);
    if (car.mode == Car::Mode::Spline && !car.dead) {
        if (const ScenePath* path = scene_.spline(car.spline)) {
            car.spline_time = std::min(path->end_frame(), car.spline_time + ScriptScene::kPathUnitsPerSecond * dt);
            car.pose = body_pose(path->pose(car.spline_time));
        }
        car.speed = length(position(car.pose) - before) / std::max(dt, 0.0001f);
        car.travelled += length(position(car.pose) - before);
        return;
    }
    float wanted = wanted_speed(car);
    if (!car.dead && car.mode != Car::Mode::Hold && car.route >= 0) {
        // Single file: a car closing on the one ahead in its lane takes its pace.
        for (const Car& other : cars_) {
            if (&other == &car || !other.active || other.route != car.route) continue;
            const float gap = other.along - car.along;
            if (gap > 0.0f && gap < 7.0f) wanted = std::min(wanted, other.speed * 0.9f);
        }
    }
    if (car.blown) {
        // A blown tyre: the car slews towards the kerb and runs down.
        car.blown_for += dt;
        wanted = std::min(wanted, std::max(0.0f, 14.0f - 9.0f * car.blown_for));
        car.lane += (2.2f - car.lane) * std::min(1.0f, 1.2f * dt);
    }
    car.speed += std::clamp(wanted - car.speed, -14.0f * dt, 10.0f * dt);
    if (car.route >= 0 && car.speed > 0) {
        // A car that starts beside the road (parked, or set down by a spline) closes in on its lane.
        car.lane += std::clamp(std::clamp(car.lane, -2.2f, 2.2f) - car.lane, -3.0f * dt, 3.0f * dt);
        car.along += car.speed * dt;
        place(car);
        if (car.blown) {
            const float slew = 0.44f * std::sin(std::min(3.4f, car.blown_for * 2.3f)) * std::exp(-car.blown_for * 0.6f);
            const Vec3 forward{car.pose[8], car.pose[9], car.pose[10]}, right{car.pose[0], 0, car.pose[2]};
            car.pose = road_car(position(car.pose), unit(forward * std::cos(slew) + right * std::sin(slew)));
        }
    }
    car.travelled += length(position(car.pose) - before);
}

// What the rifle is held on (ECameraLockOn, 0x148e30): a trigger's place, or of an element a wheel (the
// event's third word, 1 to 4), a crew member (its fourth, from 1) or else the body; plus the event's offset
// (camera update 0x1b7f54): up, along the player vehicle's nose and to its right.
std::optional<Vec3> ParisIntro::lock_point() const {
    Vec3 point;
    if (lock_trigger_ >= 0 && std::size_t(lock_trigger_) < script_.triggers().size()) {
        point = script_.triggers()[std::size_t(lock_trigger_)].pos;
    } else {
        const Car* target = car(lock_element_);
        if (!target || !target->active) return std::nullopt;
        if (lock_wheel_ >= 1 && lock_wheel_ <= 4) {
            // Which wheel each number is was not read; the front wheel on the helicopter's side is taken.
            Vec3 wheel = front_wheel_;
            const Vec3 to_door = transform_point(helicopter_, kDoor) - position(target->pose);
            if (dot(to_door, Vec3{target->pose[0], target->pose[1], target->pose[2]}) * wheel[0] < 0) wheel[0] = -wheel[0];
            point = transform_point(target->pose, wheel);
        } else if (lock_crew_ >= 1 && target->crew) {
            point = transform_point(target->pose, kGunmanSeat + Vec3{0, kGunmanChest, 0});
        } else {
            point = position(target->pose);
        }
    }
    // Of the offset only the height is used. Applied along the helicopter's nose as read, the rest puts the
    // rifle visibly off the part it is meant for (0.4 behind a wheel's centre); what it corrects for in the
    // original (which point of a wheel or body the lock reads, a frame of lag) is not known.
    return point + Vec3{0, lock_offset_[0], 0};
}

// A rifle shot. With the rifle held on a target and the swing finished it hits the part it is held on: a
// wheel goes flat ("BLOW" becomes "OUT"), a crew member takes the shot and the car is empty once he is dead
// ("EMPT"), the body takes it otherwise. Every shot is offered to the script's shot triggers along its line.
void ParisIntro::fire(std::vector<SoundEvent>& sfx) {
    --ammo_;
    ++shots_fired_;
    shot_seconds_ = 0.8f;
    sfx.push_back({"SFX_par_SniperFire", camera_.eye, 1.0f});
    const auto point = lock_point();
    const bool on_target = point && dot(view_dir_, unit(*point - camera_.eye)) > 0.99997f;   // within 0.45 degrees
    const Vec3 end = on_target ? *point + (*point - camera_.eye) * 0.1f : camera_.eye + view_dir_ * 400.0f;
    script_.shoot(camera_.eye, end, ScriptRuntime::kShotPlayer, *this);
    if (!on_target) return;
    ++targets_hit_;
    Car* target = lock_trigger_ >= 0 ? nullptr : car(lock_element_);
    if (!target || !target->active || target->dead) return;
    const Vec3 at = position(target->pose);
    if (lock_wheel_ >= 1 && lock_wheel_ <= 4) {
        if (!target->blown) sfx.push_back({"SFX_TireBlowOut", at, 1.0f});
        target->blown = true;
    } else if (lock_crew_ >= 1 && target->crew) {
        // Once he is down the rifle is still held where he stood, above the roof, and a shot passes over.
        if (target->empty) return;
        target->crew_health -= kRifleDamage;
        if (target->crew_health <= 0) target->empty = true;
    } else {
        target->health -= kRifleDamage;
        if (target->health <= 0) {
            target->health = 0;
            target->dead = true;
            sfx.push_back({"SFX_ExplosionTrans", at, 1.0f});
        }
    }
}

void ParisIntro::view() {
    gunman_pose_.reset();
    for (const Car& c : cars_) {
        // One gunman is drawn: the locked car's, else the nearest car's with its gunman alive.
        if (!c.active || c.dead || !c.crew || c.empty) continue;
        if (c.element != lock_element_ && gunman_pose_) continue;
        Mat4 seat = c.pose;
        const Vec3 feet = transform_point(c.pose, kGunmanSeat);
        std::copy(feet.begin(), feet.end(), seat.begin() + 12);
        gunman_pose_ = seat;
        if (c.element == lock_element_) break;
    }
    // A fixed or car camera asked for after a camera spline replaces it.
    const bool cut = fixed_camera_ >= 0 || car_camera_ >= 0;
    if (const auto shot = scene_.camera(clock_); shot && !cut) {
        camera_ = path_camera(*shot);
        sniper_view_ = false;
        return;
    }
    if (fixed_camera_ >= 0 && std::size_t(fixed_camera_) < cameras_.size()) {
        camera_ = cameras_[std::size_t(fixed_camera_)];
        sniper_view_ = false;
        return;
    }
    if (const Car* subject = car(car_camera_); subject && subject->active) {
        // EPlayCarCameraAnim: a camera riding with a car. Its own animation is not read; this is a plain
        // view from behind and above.
        const Vec3 at = position(subject->pose), forward{subject->pose[8], 0, subject->pose[10]};
        camera_ = {.eye = at - forward * 7.5f + Vec3{0, 2.6f, 0}, .target = at + forward * 4.0f + Vec3{0, 0.8f, 0}, .fovy = 0.79f};
        sniper_view_ = false;
        return;
    }
    const Vec3 eye = transform_point(helicopter_, kDoor);
    // The view the script sets when nothing is locked (ESetAutoDriveCamOn, camera update 0x1b825c): a
    // heading off the helicopter's nose and a pitch, in degrees.
    const Vec3 nose = unit(flat({helicopter_[8], 0, helicopter_[10]}));
    const float yaw = view_yaw_ * 0.01745329f, pitch = view_pitch_ * 0.01745329f;
    const Vec3 side{nose[2], 0, -nose[0]};
    Vec3 wanted = (nose * std::cos(yaw) + side * std::sin(yaw)) * std::cos(pitch) + Vec3{0, std::sin(pitch), 0};
    const auto point = lock_point();
    if (point) wanted = unit(*point - eye);
    if (!sniper_view_) {
        view_dir_ = wanted;                    // back from a cut
        lock_left_ = 0;
        zoom_ = zoom_target_;
    } else if (point && lock_left_ > 0 && lock_frames_ > 0) {
        // The swing onto a target (0x1b8000): each frame the view moves a growing share of what is left.
        const float share = float(lock_frames_ - lock_left_) / float(lock_frames_);
        view_dir_ = unit(view_dir_ + (wanted - view_dir_) * share, wanted);
        --lock_left_;
    } else if (point) {
        view_dir_ = wanted;
    } else {
        // Letting go: the original cuts back to the set view; the port eases it.
        view_dir_ = unit(view_dir_ + (wanted - view_dir_) * std::min(1.0f, 6.0f * kTickDt), wanted);
    }
    zoom_ += std::clamp(zoom_target_ - zoom_, -zoom_rate_, zoom_rate_);
    camera_ = {.eye = eye, .target = eye + view_dir_ * 40.0f, .fovy = kWideFov + (kScopeFov - kWideFov) * zoom_};
    sniper_view_ = true;
}

ParisIntro::Result ParisIntro::tick(const PadState& pad, std::vector<SoundEvent>& sfx) {
    if (!active()) return result_;
    sfx_ = &sfx;
    input_.push(pad);
    if (seconds_ == 0.0f) {
        sfx.push_back({"SFX_par_SniperInit", camera_.eye, 0.8f});
        script_.start(*this);
        // The player's car starts on trigger 685; here the player is already in the helicopter.
        script_.fire_trigger(kStartTrigger, *this);
        for (Car& car : cars_) {
            const AiElement* element = scene_.ai().element(car.element);
            car.active = !(element->flags & 0x02);
            if (!car.active) continue;
            command(car, element->default_command, -1);
        }
    }
    seconds_ += kTickDt;
    // Game time, which ESetSimRate slows: paths, cars, cameras and the script's timers all run on it.
    const float dt = sim_rate_ * kTickDt;
    clock_ += dt;
    const float shot_before = shot_seconds_;
    shot_seconds_ = std::max(0.0f, shot_seconds_ - kTickDt);
    if (shot_before > 0.48f && shot_seconds_ <= 0.48f) sfx.push_back({"SFX_par_sniperBolt", camera_.eye, 0.9f});
    if (ammo_ == 0 && (reload_ += kTickDt) > 1.6f) {
        ammo_ = kMagazine;
        reload_ = 0;
    }
    if (sniper_view_ && ammo_ > 0 && shot_seconds_ == 0 && input_.pressed(kPadR1)) fire(sfx);
    prompt_seconds_ = std::max(0.0f, prompt_seconds_ - kTickDt);

    std::vector<Vec3> impacts;
    scene_.tick(dt, clock_, position(helicopter_), nullptr, *this, sfx, impacts);
    const Vec3 flown_from = position(helicopter_);
    if (const auto pose = scene_.player_pose()) helicopter_ = body_pose(*pose);
    helicopter_speed_ = length(flat(position(helicopter_) - flown_from)) / dt;
    for (Car& car : cars_) {
        if (!car.active) continue;
        const Vec3 before = position(car.pose);
        move(car, dt);
        if (!car.active || car.dead) continue;
        ScriptToucher body;
        body.pos = position(car.pose);
        body.velocity = (body.pos - before) * (1.0f / dt);
        body.forward = {car.pose[8], 0, car.pose[10]};
        body.right = {car.pose[0], 0, car.pose[2]};
        body.radius = 3.0f;
        body.half = {1.4f, 1.2f, 3.2f};
        script_.touch(body, ScriptRuntime::kToucherAi, *this);
    }
    {
        // The helicopter is the player's vehicle: the triggers strung along its path are for it.
        ScriptToucher body;
        body.pos = position(helicopter_);
        body.velocity = (body.pos - flown_from) * (1.0f / dt);
        body.forward = unit({helicopter_[8], 0, helicopter_[10]});
        body.right = {body.forward[2], 0, -body.forward[0]};
        body.radius = 2.0f;
        body.half = {1.5f, 1.5f, 3.0f};
        script_.touch(body, ScriptRuntime::kToucherPlayer, *this);
    }
    script_.tick(dt, *this);

    if (chain_released_) crane_ramp_frame_ = std::min(25.0f, crane_ramp_frame_ + 15.0f * dt);
    // Pursuers with their guns on fire a burst at the car they are after now and then.
    tracer_time_ -= kTickDt;
    if (tracer_time_ <= 0.0f) pursuit_tracer_.reset();
    if (clock_ >= next_burst_) {
        next_burst_ = clock_ + 1.45f;
        for (const Car& gun : cars_) {
            if (!gun.active || gun.dead || gun.empty || !gun.fire || !gun.crew) continue;
            const Car* prey = car(gun.target >= 0 && gun.target != gun.element ? gun.target : kDominiqueQuay);
            if (prey && !prey->active) prey = car(kDominiqueSite);
            if (!prey || !prey->active || length(position(prey->pose) - position(gun.pose)) > 60.0f) continue;
            const Vec3 from = transform_point(gun.pose, {0, 0.95f, 0.7f});
            pursuit_tracer_ = PursuitTracer{from, transform_point(prey->pose, {0.9f, 0.50f, -0.9f})};
            tracer_time_ = 0.11f;
            sfx.push_back({"SFX_par_hmachgun1", from, 0.84f});
            break;
        }
    }
    view();
    for (Actor& actor : actors_) {
        const Car* c = car(actor.roster_slot);
        actor.visible = c && c->active;
        if (c) actor.pose = c->pose, actor.distance_travelled = c->travelled;
    }
    sfx_ = nullptr;
    return result_;
}

void ParisIntro::event(const ScriptEvent& event, bool) {
    using Kind = ScriptArg::Kind;
    const std::string_view name = event_name(event.id);
    const auto arg = [&](std::size_t i, Kind kind) -> const ScriptArg* {
        return i < event.args.size() && event.args[i].kind == kind ? &event.args[i] : nullptr;
    };
    const auto car_of = [&](std::size_t i) -> Car* {
        const ScriptArg* who = arg(i, Kind::AiElement);
        return who ? car(who->index) : nullptr;
    };
    const auto place = [&](std::size_t i) -> std::optional<Vec3> {
        const ScriptArg* where = arg(i, Kind::Trigger);
        if (!where || std::size_t(where->index) >= script_.triggers().size()) return std::nullopt;
        return script_.triggers()[std::size_t(where->index)].pos;
    };
    // The scene keeps the helicopter's path, the camera splines and the streams.
    std::vector<SoundEvent> streams;
    const bool taken = scene_.event(event, clock_, &streams);
    if (sfx_)
        for (SoundEvent& stream : streams) {
            stream.pos = camera_.eye;
            sfx_->push_back(std::move(stream));
        }
    if (taken) return;

    if (name == "EActivateAIElement") {
        Car* c = car_of(0);
        if (!c || c->active) return;
        const AiElement* element = scene_.ai().element(c->element);
        c->active = true;
        c->dead = c->blown = c->empty = false;
        c->speed = c->blown_for = 0;
        c->route = -1;
        c->health = element->health > 0 ? element->health : 100.0f;
        c->crew_health = c->crew ? element->crew.front().health : 0.0f;
        c->pose = road_car(element->position + Vec3{0, kChassis, 0}, unit(flat(element->forward)));
        command(*c, element->default_command, -1);
    } else if (name == "EDeactivateAIElement") {
        if (Car* c = car_of(0)) c->active = false;
    } else if (name == "EKillAIElement") {
        Car* c = car_of(0);
        if (!c || !c->active || c->dead) return;
        c->dead = true;
        c->health = 0;
        if (sfx_) sfx_->push_back({"SFX_ExplosionTrans", position(c->pose), 1.0f});
    } else if (name == "EAICommand") {
        const ScriptArg* order = arg(0, Kind::AiController);
        Car* c = car_of(2);
        const ScriptArg* target = arg(1, Kind::AiElement);
        if (order && c) command(*c, order->index, target ? target->index : -1);
    } else if (name == "EAIElementFireOn" || name == "EAIElementFireOff") {
        if (Car* c = car_of(0)) c->fire = name == "EAIElementFireOn";
    } else if (name == "ESetSimRate") {
        if (!event.args.empty()) sim_rate_ = std::clamp(event.args[0].as_float(), 0.05f, 4.0f);
    } else if (name == "EPlayCameraAnim") {
        fixed_camera_ = event.args.empty() ? -1 : record_index(event.args[0].text, 64);
        car_camera_ = -1;
    } else if (name == "EPlayCarCameraAnim") {
        const ScriptArg* who = arg(0, Kind::AiElement);
        car_camera_ = who ? who->index : -1;
        fixed_camera_ = -1;
    } else if (name == "EPlayCameraSpline") {
        fixed_camera_ = car_camera_ = -1;
    } else if (name == "EEndCameraAnim") {
        fixed_camera_ = car_camera_ = -1;
    } else if (name == "ECameraLockOn") {
        // (element, trigger, wheel, crew member, up, along, right, frames, flag); all zero lets go, and the
        // scope comes down with it.
        const ScriptArg* who = arg(0, Kind::AiElement);
        const ScriptArg* where = arg(1, Kind::Trigger);
        const auto number = [&](std::size_t i) { return i < event.args.size() ? event.args[i].as_int() : 0; };
        const auto real = [&](std::size_t i) { return i < event.args.size() ? event.args[i].as_float() : 0.0f; };
        lock_element_ = who ? who->index : -1;
        lock_trigger_ = where ? where->index : -1;
        lock_wheel_ = number(2);
        lock_crew_ = number(3);
        lock_offset_ = {real(4), real(5), real(6)};
        lock_frames_ = lock_left_ = locked() ? number(7) : 0;
        if (!locked()) zoom_target_ = 0, zoom_rate_ = 0.1f, prompt_seconds_ = 0;
    } else if (name == "ECameraZoom") {
        // (percent, sixtieths of a second to get there) (0x1493c4).
        if (event.args.size() > 1) {
            zoom_target_ = std::clamp(float(event.args[0].as_int()) * 0.01f, 0.0f, 1.0f);
            zoom_rate_ = 1.0f / float(std::max(1, event.args[1].as_int()));
        }
    } else if (name == "EButtonMsgOn") {
        prompt_seconds_ = event.args.size() > 1 ? event.args[1].as_float() : 5.0f;
    } else if (name == "EButtonMsgOff") {
        prompt_seconds_ = 0;
    } else if (name == "ESetAutoDriveCamOn" || name == "ESetAutoDriveCamOnMovie") {
        if (event.args.size() > 1) view_yaw_ = event.args[0].as_float(), view_pitch_ = event.args[1].as_float();
    } else if (name == "EPlayerLose") {
        failed_ = true;
    } else if (name == "ECustomTransition") {
        // The ride's last list: the transition into the car chase.
        result_ = Result::Complete;
    } else if (name == "EPlaySoundPos") {
        const ScriptArg* sound = arg(2, Kind::Text);
        const auto at = place(0);
        if (sfx_ && sound && at && !(event.args.size() > 3 && event.args[3].as_int() != 0))
            sfx_->push_back({sound->text, *at, 0.9f});
    } else if (name == "ESpawnExplosionStatic") {
        if (const auto at = place(0); at && sfx_) sfx_->push_back({"SFX_ExplosionTrans", *at, 1.0f});
    } else if (name == "EPlaySystemAnim") {
        // The crane's load coming down once the chain is cut (instance 132224, in the chain's own list).
        for (const ScriptArg& word : event.args)
            if (word.text.ends_with("::132224")) chain_released_ = true;
    } else if (name == "EFireRandomTrigger") {
        for (const ScriptArg& word : event.args)
            if (word.kind == Kind::Trigger) {
                script_.fire_trigger(std::size_t(word.index), *this);
                break;
            }
    }
}

float ParisIntro::target_health(int kind, int ai_element) {
    if (kind != 4) return 100.0f;
    const Car* c = car(ai_element);
    return !c ? 100.0f : c->dead ? 0.0f : c->health;
}

bool ParisIntro::target_property(int kind, int ai_element, std::uint32_t property, std::int32_t) {
    const Car* c = kind == 4 ? car(ai_element) : nullptr;
    if (!c || !c->active) return false;
    return property == kBlow ? c->blown : property == kEmpt ? c->empty : false;
}

}  // namespace nf::driving
