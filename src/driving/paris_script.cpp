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
constexpr int kWeaponSmoke = 11, kWeaponMissiles = 18, kWeaponBoost = 3, kWeaponEmp = 14;
}  // namespace

void Mission::start_paris_script() {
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
        if (weapon == kWeaponMissiles && player_weapons_.ammo(SecondaryKind::Missiles) == 0)
            player_weapons_.add_ammo(SecondaryKind::Missiles, 4);
        if (weapon == kWeaponEmp) objective_ = "Disable the bomb van with the EMP";
        return true;
    }
    if (name == "EGadgetOn") {
        // (gadget, seconds): the HUD shows the gadget's tile. 0 comes with the smoke, 1 with weapon 18, 2 with
        // the EMP and 3 with the boost.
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
    // The bridge: the script tests the car's speed at the ramp (above 50 it cuts to the jump camera in slow
    // motion, below it the car falls short and the mission is lost). The port still stages the jump itself.
    if (name == "EFireTriggerSpeedCondition") return true;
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
        actor->active = true;
        if (!element) return true;
        if (const auto role = role_of_command(element->default_command))
            actor->driver->set_role(paris_role(*element, *role));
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

// The chase's countdown is the script's timer 3; before the script starts it the full five minutes show.
float Mission::paris_script_time() const {
    return script_->timer_running(kChaseTimer) ? std::max(0.0f, script_->timer_seconds(kChaseTimer)) : 300.0f;
}

}  // namespace nf::driving
