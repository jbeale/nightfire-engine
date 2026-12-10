#include "driving/mission.hpp"

#include <algorithm>
#include <cmath>


namespace nf::driving {

// Paris Prelude's car chase on the mission's own script (see docs/status.md, "Paris chase on its script").
//
// The script covers the whole mission: the helicopter ride (stages 19, 5, 6, 8, 13) and then the chase.
// The ride is paris_intro.cpp, with a script instance of its own; this is the chase. The hand-over is trigger
// 741's list (el#742), which the script itself keeps for leaving the ride early: it ends the player's
// spline, sets the car down at trigger 683 at 35 units a second and takes the ride's cast off stage.
//
// What the script decides from there: who is on stage and under which command, the speech and music, the
// five-minute countdown (timer 3) and what happens when it runs out, the gadget hand-outs, the resets out of
// the river, the win and the ways to lose. What is still the port's: how a car drives (AiDriver and the lane
// follower), the bomb van's route, the bridge jump and the closing shot.

namespace {
constexpr int kBombVan = 1;              // AI element 1, `paris_bombvan`
constexpr int kLeaveRideTrigger = 741;   // el#742
constexpr int kChaseTimer = 3;           // el#688: 300 s
constexpr int kNukeCommand = 45;         // el#678 sends the van down path_SEQ5STDVan when time runs out
// SWeaponManager types named by ESetSpecialWeapon. Which gadget each number is is inferred from where the
// script hands it out and the speech beside it, not read from the weapon table.
constexpr int kWeaponSmoke = 11, kWeaponTwoWheels = 18, kWeaponBoost = 3, kWeaponEmp = 14;
}  // namespace

void Mission::start_paris_script() {
    paris_routes_ = load_tagged_routes(level_.carp(), data_.route);
    start_mission_script(difficulty_);
    script_->fire_trigger(kLeaveRideTrigger, *this);
    // The car is launched down the street at 35 units a second. The port seeds its own traffic along the
    // route (the script's ESpawnTraffic events are not what places it), so the lane ahead is cleared here.
    const Vec3 at = session_.player_position(), ahead = session_.player_forward();
    for (AiCar& car : ai_) {
        if (car.roster_slot >= 0 || !car.driver) continue;
        const Vec3 offset = car.driver->position() - at;
        const float along = dot(offset, ahead);
        if (along > -10.0f && along < 160.0f && length(offset - ahead * along) < 9.0f) car.active = false;
    }
}

// An AICo command for a chase car: navigation (4 a tagged route, 2 and 3 pursuit, 1 stop), attack mode, speed
// limit, minimum distance and scaler, and the element it is aimed at (-1 the player). The teleport byte sets
// the car down at the command's own place first.
void Mission::paris_order(AiCar& actor, int command, int target) {
    const AiCommand* order = script_scene_ ? script_scene_->ai().command(command) : nullptr;
    if (!order || !actor.driver) return;
    const float yaw = std::atan2(order->forward[0], order->forward[2]);
    if (order->teleport) {
        actor.driver->reset(order->target + Vec3{0, 0.4f, 0}, yaw, session_.collision(), true);
        actor.order_route = -1;
        actor.paris_lane = -1;
    }
    actor.order_attack = order->attack;
    actor.order_limit = order->speed_limit;
    actor.order_min = order->min_distance;
    actor.order_scaler = order->speed_scaler;
    actor.order_target = target;
    const Vec3 at = actor.driver->position();
    if (order->navigate == 4) {
        actor.order_nav = order->speed_limit > 0 ? 2 : 1;
        int found = -1;
        float best = 45.0f;
        for (std::size_t i = 0; i < paris_routes_.size(); ++i) {
            if (paris_routes_[i].id != order->route) continue;
            float off = 0;
            paris_routes_[i].project(at, nullptr, &off);
            if (off < best) best = off, found = int(i);
        }
        if (found >= 0 && found != actor.order_route) {
            actor.order_route = found;
            actor.order_along = paris_routes_[std::size_t(found)].project(at);
        }
        if (actor.order_route < 0 && actor.order_nav == 2) actor.order_nav = 3;   // no such road here: by the graph
    } else if (order->navigate == 2 || order->navigate == 3) {
        actor.order_nav = 3;
        actor.order_route = -1;
    } else if (order->navigate == 1) {
        actor.order_nav = 1;
    }
    if (order->start_speed > 0 && actor.order_nav != 1) {
        const Axes axes = actor.driver->vehicle().body().axes();
        actor.driver->vehicle().set_scene_pose(actor.driver->position(), axes, axes.forward * order->start_speed);
    }
}

// The speed the order's attack mode asks for (AIGroundVehicle::DoAttackMode, 0x12e808), as in the ride
// (ParisIntro::wanted_speed): 15 the road's recorded speed banded to the target, 14 pacing it, 13 pursuit.
float Mission::paris_order_speed(const AiCar& actor, float base) const {
    Vec3 to = session_.player_position() - actor.driver->position();
    float pace = session_.player_speed();
    if (actor.order_target >= 0 && actor.order_target != actor.roster_slot) {
        const auto prey = std::ranges::find(ai_, actor.order_target, &AiCar::roster_slot);
        if (prey != ai_.end() && prey->active && prey->driver) {
            to = prey->driver->position() - actor.driver->position();
            pace = std::abs(prey->driver->speed());
        }
    } else if (actor.order_target == actor.roster_slot) {
        to = {};   // aimed at itself: always "inside the minimum distance", so it runs at its limit
        pace = std::abs(actor.driver->speed());
    }
    to[1] = 0;
    const float distance = length(to), reach = actor.order_min;
    const bool ahead = dot(actor.driver->forward(), to) >= 0.0f;
    float want = actor.order_limit;
    if (actor.order_attack == 13) {
        if (distance < reach) want = ahead ? 0.8f * pace : std::max(30.0f, pace * actor.order_scaler);
        else want = std::max(30.0f, pace * std::min(actor.order_scaler, 0.75f * distance / std::max(reach, 1.0f))) *
                    (distance > 2.0f * reach ? actor.order_scaler : 1.0f);
    } else if (actor.order_attack == 15) {
        want = distance < reach || ahead ? std::max(base, 1.1f * pace)
             : distance >= 2.0f * reach ? 0.75f * base : std::max(0.85f * base, 0.85f * pace);
    } else if (actor.order_attack == 14) {
        want = std::max(10.0f, distance < reach || ahead ? pace * actor.order_scaler : 0.8f * pace);
    }
    return std::min(want, actor.order_limit);
}

// Where a car under a route order steers and how fast: a point kept ahead on its tagged route, at the
// attack mode's speed. The original steers a physical car at such a point too; the look-ahead, the easing
// into bends and the reset of a car that has left its road are the port's.
TrafficTarget Mission::paris_route_target(AiCar& actor) {
    const TaggedRoute& route = paris_routes_[std::size_t(actor.order_route)];
    const Vec3 position = actor.driver->position();
    float off = 0;
    const float nearest = route.project(position, nullptr, &off);
    if (nearest > actor.order_along && nearest < actor.order_along + 40.0f) actor.order_along = nearest;
    const auto heading_at = [&](float along) {
        Vec3 d = route.point(along + 1.5f) - route.point(along - 1.5f);
        d[1] = 0;
        const float n = length(d);
        return n > 1e-4f ? d * (1.0f / n) : actor.driver->forward();
    };
    if (off > 13.0f || actor.driver->vehicle().body().axes().up[1] < 0.35f) actor.paris_lost_road_time += kTickDt;
    else actor.paris_lost_road_time = 0.0f;
    if (actor.paris_lost_road_time > 0.8f) {
        const Vec3 h = heading_at(actor.order_along);
        actor.driver->reset(route.point(actor.order_along), std::atan2(h[0], h[2]), session_.collision(), true);
        actor.paris_lost_road_time = 0.0f;
    }
    const float preview = 5.8f + std::abs(actor.driver->speed()) * 0.32f;
    const float remaining = route.length() - actor.order_along;
    const Vec3 here = heading_at(actor.order_along), there = heading_at(actor.order_along + preview * 1.6f);
    float speed = paris_order_speed(actor, route.speed(actor.order_along));
    speed = std::lerp(std::min(speed, 9.0f), speed, std::clamp(dot(here, there), 0.0f, 1.0f));
    speed = std::min(speed, std::max(0.0f, (remaining - 2.2f) * 0.72f));
    return {route.point(std::min(actor.order_along + preview, route.length())), there, speed, true};
}

// The role for an element under a command. Elements flagged 0x40 are the ones that never attack (the bomb
// van and its decoys, the courier truck, Dominique's car): a route driven by one of those is an escape, not a
// chase. The roadblock truck keeps its authored place, as in the port.
AiRole Mission::paris_role(const AiElement& element, AiRole role) const {
    if (element.model == "road_block_truck") return AiRole::Parked;
    if ((element.flags & 0x40) && role == AiRole::Pursuer) return AiRole::Fleeing;
    return role;
}

bool Mission::paris_script_event(const ScriptEvent& event, std::string_view name) {
    using Kind = ScriptArg::Kind;
    const auto arg = [&](std::size_t i, Kind kind) -> const ScriptArg* {
        return i < event.args.size() && event.args[i].kind == kind ? &event.args[i] : nullptr;
    };
    const auto actor_of = [&](const ScriptArg* who) {
        return who ? std::ranges::find(ai_, who->index, &AiCar::roster_slot) : ai_.end();
    };
    if (name == "EResetPlayerCarPos") {
        // 0x156460: the car is set at the trigger's place facing the trigger's way, and its velocity becomes
        // that direction times the float. The float is a speed.
        const ScriptArg* where = arg(0, Kind::Trigger);
        if (!where || std::size_t(where->index) >= script_->triggers().size()) return true;
        const ScriptTrigger& spot = script_->triggers()[std::size_t(where->index)];
        Vec3 forward{spot.forward[0], 0, spot.forward[2]};
        const float flat = length(forward);
        forward = flat > 1e-4f ? forward * (1.0f / flat) : Vec3{0, 0, 1};
        const float yaw = std::atan2(forward[0], forward[2]);
        session_.place_at_start(spot.pos + Vec3{0, 0.5f, 0}, yaw);
        const float speed = event.args.size() > 1 ? event.args[1].as_float() : 0.0f;
        const Vec3 at = session_.player_position();
        const Vec3 right{forward[2], 0, -forward[0]};
        // set_scene_car_pose takes a scene matrix: forward, up, then the negative of right.
        const Mat4 pose{forward[0], 0, forward[2], 0, 0, 1, 0, 0, -right[0], 0, -right[2], 0, at[0], at[1], at[2], 1};
        session_.set_scene_car_pose(pose, forward * speed, true);
        paris_supported_position_ = at;
        paris_supported_yaw_ = yaw;
        return true;
    }
    if (name == "ESetSpecialWeapon") {
        const int weapon = event.args.empty() ? -1 : event.args[0].as_int();
        paris_emp_available_ = weapon == kWeaponEmp;
        if (weapon == kWeaponSmoke && player_weapons_.gadget_count(GadgetKind::Smoke) == 0)
            player_weapons_.add_gadget(GadgetKind::Smoke);
        if (weapon == kWeaponBoost && player_weapons_.gadget_count(GadgetKind::Boost) == 0)
            player_weapons_.add_gadget(GadgetKind::Boost);
        paris_two_wheels_ready_ = weapon == kWeaponTwoWheels;
        if (weapon == kWeaponEmp) objective_ = "Disable the bomb van with the EMP";
        return true;
    }
    if (name == "ETwoWheelsOff" || name == "ETwoWheelsOn") {
        paris_two_wheels_ = name == "ETwoWheelsOn";
        return true;
    }
    if (name == "EGadgetOn") {
        // (gadget, seconds): the HUD shows the gadget's tile. 0 comes with the smoke, 1 with the two-wheel
        // gadget before the alley, 2 with the EMP and 3 with the boost.
        hud_.q_gadget = event.args.empty() ? -1 : event.args[0].as_int();
        hud_.q_gadget_seconds = event.args.size() > 1 ? event.args[1].as_float() : 5.0f;
        hud_.q_gadget_start = hud_.time_s;
        return true;
    }
    if (name == "EFireRandomTrigger") {
        // Up to eight triggers with a chance each. Every use in this mission gives 100; the first one named
        // is fired.
        for (const ScriptArg& word : event.args)
            if (word.kind == Kind::Trigger) {
                script_->fire_trigger(std::size_t(word.index), *this);
                break;
            }
        return true;
    }
    if (name == "EFireTriggerSpeedCondition") {
        // (trigger, speed, below) (0x14c8c8): fires the trigger if the car is faster than `speed`, or slower
        // when the flag is set. At the bridge ramp (trigger 630, above 50) it arms trigger 657 on the far
        // side. The two triggers that would lose the mission for a slow car are never enabled, so a car that
        // falls short only gets the reset out of the river. The port's staged crossing carries any car over.
        const ScriptArg* which = arg(0, Kind::Trigger);
        const float speed = event.args.size() > 1 ? float(event.args[1].as_int()) : 0.0f;
        const bool below = event.args.size() > 2 && event.args[2].as_int() != 0;
        if (which && (session_.player_speed() < speed) == below) script_->fire_trigger(std::size_t(which->index), *this);
        return true;
    }
    if (name == "EControlToCPU") {
        script_car_stop_ = true;   // only used when time runs out: the car is taken away and stopped
        return true;
    }
    if (name == "EObjectiveAdd") {
        const int text = event.args.size() > 1 ? event.args[1].as_int() : 0;
        if (text == 8722) {
            objective_ = "Pursue the bomb van";
            message(objective_, 4.0f);
        }
        return true;
    }
    if (name == "EObjectivePass") {
        objective_ = "Bomb van intercepted";
        return true;
    }
    if (name == "EActivateAIElement") {
        const auto actor = actor_of(arg(0, Kind::AiElement));
        if (actor == ai_.end()) return true;
        if (actor->roster_slot == kBombVan) {
            launch_paris_van();
            return true;
        }
        const AiElement* element = script_scene_->ai().element(actor->roster_slot);
        if (!element) {
            actor->active = true;
            return true;
        }
        if (!actor->active) {
            // On stage where it was placed, under its default command.
            actor->driver->reset(element->position + Vec3{0, 0.4f, 0}, std::atan2(element->forward[0], element->forward[2]),
                                 session_.collision(), true);
            actor->order_nav = 0;
            actor->order_route = actor->paris_lane = -1;
        }
        actor->active = true;
        if (const auto role = role_of_command(element->default_command))
            actor->driver->set_role(paris_role(*element, *role));
        paris_order(*actor, element->default_command, -1);
        return true;
    }
    if (name == "EAICommand") {
        // (command, target, element): target 0 is the player.
        const ScriptArg* command = arg(0, Kind::AiController);
        const auto actor = actor_of(arg(2, Kind::AiElement));
        if (!command || actor == ai_.end()) return true;
        if (actor->roster_slot == kBombVan) {
            if (command->index == kNukeCommand) paris_out_of_time_ = true;
            return true;   // the van keeps the port's route
        }
        const AiElement* element = script_scene_->ai().element(actor->roster_slot);
        if (!element) return true;
        if (const auto role = role_of_command(command->index)) actor->driver->set_role(paris_role(*element, *role));
        const ScriptArg* target = arg(1, Kind::AiElement);
        paris_order(*actor, command->index, target ? target->index : -1);
        return true;
    }
    if (name == "EPlaySoundPos") {
        // A bank sound at a trigger's place (the roadblock truck's reversing tone, the collapsing arch). The
        // fourth word marks a loop, which is not played.
        const ScriptArg* where = arg(0, Kind::Trigger);
        const ScriptArg* sound = arg(2, Kind::Text);
        if (where && sound && std::size_t(where->index) < script_->triggers().size() &&
            !(event.args.size() > 3 && event.args[3].as_int() != 0))
            sfx_.push_back({sound->text, script_->triggers()[std::size_t(where->index)].pos, 0.9f});
        return true;
    }
    if (name == "ESpawnExplosionStatic") {
        // The device going off five seconds after the countdown ends (stage 29).
        if (paris_out_of_time_ && state_ == MissionState::Running) {
            state_ = MissionState::Lost;
            banner_ = "MISSION FAILED - time expired";
            hud_.lost = true;
            hud_.banner = banner_;
        }
        return true;
    }
    if (name == "EPlayerWin") {
        // (1, 1) follows the EMP by two seconds: the port's closing shot of the van takes over and ends in
        // the win. (1, 0) is the win itself.
        if (state_ != MissionState::Running || paris_finale_start_ >= 0) return true;
        if (event.args.size() > 1 && event.args[1].as_int() == 1) {
            paris_finale_start_ = ticks_;
            projectiles_.clear();
            for (auto& other : ai_)
                if (other.roster_slot != kBombVan) other.active = false;
            return true;
        }
        return false;
    }
    if (name == "EPlayerLose") {
        if (state_ != MissionState::Running) return true;
        const auto van = std::ranges::find(ai_, kBombVan, &AiCar::roster_slot);
        const bool van_destroyed = van != ai_.end() && van->active && !van->live();
        state_ = MissionState::Lost;
        banner_ = van_destroyed ? "MISSION FAILED - bomb van destroyed"
                : paris_out_of_time_ ? "MISSION FAILED - time expired" : "MISSION FAILED";
        hud_.lost = true;
        hud_.banner = banner_;
        return true;
    }
    return false;
}

// The car up on its right wheels. The original tips the simulated car; here the driven car stays level and
// is drawn rolled about the line of its right wheels, and standing cars do not stop it (mission.cpp).
std::optional<Mat4> Mission::paris_two_wheel_lift() const {
    if (paris_two_wheel_lean_ <= 0.001f) return std::nullopt;
    const Axes axes = session_.vehicle().body().axes();
    const float angle = -paris_two_wheel_lean_ * 0.87f;   // 50 degrees, left side up
    const float c = std::cos(angle), s = std::sin(angle);
    const Vec3 k = axes.forward;
    const Vec3 pivot = session_.player_position() + axes.right * 0.9f - axes.up * 0.6f;
    // Rodrigues: rotation about the forward axis, as the columns of a column-major matrix.
    const auto column = [&](const Vec3& v) { return v * c + cross(k, v) * s + k * (dot(k, v) * (1.0f - c)); };
    const Vec3 x = column({1, 0, 0}), y = column({0, 1, 0}), z = column({0, 0, 1});
    const Vec3 moved = x * pivot[0] + y * pivot[1] + z * pivot[2];
    const Vec3 t = pivot - moved;
    return Mat4{x[0], x[1], x[2], 0, y[0], y[1], y[2], 0, z[0], z[1], z[2], 0, t[0], t[1], t[2], 1};
}

// The chase's countdown is the script's timer 3; before the script starts it the full five minutes show.
float Mission::paris_script_time() const {
    return script_->timer_running(kChaseTimer) ? std::max(0.0f, script_->timer_seconds(kChaseTimer)) : 300.0f;
}

}  // namespace nf::driving
