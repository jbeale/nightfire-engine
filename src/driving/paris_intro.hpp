#pragma once

#include <optional>
#include <vector>

#include "driving/camera_target.hpp"
#include "driving/car_weapons.hpp"
#include "driving/mission_data.hpp"
#include "driving/script_runtime.hpp"
#include "driving/script_scene.hpp"
#include "game/input.hpp"

namespace nf::driving {

class TrackCollision;

// Paris Prelude's helicopter ride, run by the mission's own script (docs/status.md, "Paris Prelude: the
// helicopter ride runs on the script").
//
// The script puts the player on `path_Helicopter02` and from then on decides the pace of the flight, every
// cut to an authored camera, which cars are on stage and under which command, what the rifle is locked on
// and how long each shot may take, the speech and music, and how the ride ends or fails. This class is the
// script's host for that stretch. What it supplies itself: how a car under a road command moves (along its
// tagged route, see `wanted_speed`), what a shot does to the part the rifle is locked on, and the view from
// the helicopter's door.
class ParisIntro : private ScriptRuntime::Host {
public:
    enum class Result { Running, Complete };
    static constexpr int kFleeingCarSlot = 11;
    struct Actor {
        int roster_slot = -1;
        Mat4 pose{};
        bool visible = false;
        float distance_travelled = 0;
    };
    struct PursuitTracer { Vec3 from; Vec3 to; };

    ParisIntro(const CarpFile& carp, const MissionData& data, const TrackCollision& collision, Vec3 front_wheel,
               int difficulty = 0);
    Result tick(const PadState& pad, std::vector<SoundEvent>& sfx);

    bool active() const { return result_ == Result::Running && !failed_; }
    bool failed() const { return failed_; }
    const CameraPose& camera() const { return camera_; }
    const Mat4& helicopter() const { return helicopter_; }
    const std::vector<Actor>& actors() const { return actors_; }
    bool aiming() const { return sniper_view_ && zoom_ > 0.3f; }
    bool zooming() const { return aiming(); }
    bool auto_aim() const { return aiming() && locked(); }
    bool fire_prompt() const { return aiming() && prompt_seconds_ > 0 && ammo_ > 0; }
    bool show_rifle() const { return sniper_view_ && !aiming(); }
    bool at_handoff() const { return false; }
    float shot_seconds() const { return shot_seconds_; }
    float seconds() const { return seconds_; }
    int ammo() const { return ammo_; }
    int shots_fired() const { return shots_fired_; }
    int targets_hit() const { return targets_hit_; }
    const char* objective() const { return "Protect Dominique"; }
    const char* instruction() const;
    std::optional<Vec3> chain_target() const;
    bool chain_released() const { return chain_released_; }
    const std::optional<Mat4>& player_pose() const { return player_pose_; }
    const std::optional<Mat4>& gunman_pose() const { return gunman_pose_; }
    const std::optional<PursuitTracer>& pursuit_tracer() const { return pursuit_tracer_; }
    float crane_ramp_frame() const { return crane_ramp_frame_; }

private:
    static constexpr int kMagazine = 6;

    // One continuous run of road segments carrying the same route tag (`rs` +90), with the speed recorded
    // on each segment (+76).
    struct Route {
        int id = 0;
        std::vector<Vec3> points;
        std::vector<float> distances, speeds;   // distance at each point; speed of the segment after it
        float length() const { return distances.back(); }
        Vec3 point(float along) const;
        float speed(float along) const;
        // The distance along the route nearest `p`; `side` is how far right of it `p` lies, `off` how far away.
        float project(const Vec3& p, float* side = nullptr, float* off = nullptr) const;
    };

    struct Car {
        enum class Mode { Hold, Road, Pursue, Spline };
        int element = -1;
        bool active = false, dead = false, blown = false, empty = false, fire = true, crew = false;
        Mode mode = Mode::Hold;
        int route = -1;                 // index into routes_
        float along = 0, lane = 0, speed = 0;
        int attack = 0;                 // the command's attack mode: 13 pursue, 14 pace, 15 the road's speed
        float limit = 0, min_distance = 15, scaler = 1.1f;
        int target = -1;                // the element the command names, or -1 for the player
        int spline = -1;
        float spline_time = 0;
        float health = 100, crew_health = 0, blown_for = 0;
        Mat4 pose{};
        float travelled = 0;
    };

    void event(const ScriptEvent& event, bool immediate) override;
    float target_health(int kind, int ai_element) override;
    bool target_property(int kind, int ai_element, std::uint32_t property, std::int32_t value) override;

    bool locked() const { return lock_element_ >= 0 || lock_trigger_ >= 0; }
    Car* car(int element);
    const Car* car(int element) const;
    void command(Car& car, int command, int target);
    void join_route(Car& car, int id);
    void place(Car& car);
    float wanted_speed(const Car& car) const;
    void move(Car& car, float dt);
    void fire(std::vector<SoundEvent>& sfx);
    std::optional<Vec3> lock_point() const;
    void view();

    ScriptRuntime script_;
    ScriptScene scene_;
    const TrackCollision& collision_;
    std::vector<Route> routes_;
    std::vector<Car> cars_;
    std::vector<Actor> actors_;
    std::vector<CameraPose> cameras_;      // the track's fixed cameras, by Cams index
    std::vector<SoundEvent>* sfx_ = nullptr;
    CameraPose camera_{};
    Mat4 helicopter_{};
    std::optional<Mat4> player_pose_;
    std::optional<Mat4> gunman_pose_;
    std::optional<PursuitTracer> pursuit_tracer_;
    Vec3 front_wheel_{};
    float seconds_ = 0, clock_ = 0, sim_rate_ = 1;
    float shot_seconds_ = 0, reload_ = 0;
    float tracer_time_ = 0, next_burst_ = 1.0f;
    float crane_ramp_frame_ = 0;
    float view_yaw_ = -60, view_pitch_ = -20;
    int fixed_camera_ = -1, car_camera_ = -1;
    // ECameraLockOn: an element or a trigger, which part of the element (a wheel, a crew member, else the
    // body), an offset, and the frames the view takes to swing on.
    int lock_element_ = -1, lock_trigger_ = -1;
    int lock_wheel_ = 0, lock_crew_ = 0;
    Vec3 lock_offset_{};                   // up, along the helicopter's nose, to the helicopter's right
    int lock_frames_ = 0, lock_left_ = 0;
    Vec3 view_dir_{0, 0, 1};
    float zoom_ = 0, zoom_target_ = 0, zoom_rate_ = 0;   // ECameraZoom
    float prompt_seconds_ = 0;             // EButtonMsgOn
    float helicopter_speed_ = 0;
    int ammo_ = kMagazine, shots_fired_ = 0, targets_hit_ = 0;
    bool sniper_view_ = true, chain_released_ = false, failed_ = false;
    Result result_ = Result::Running;
    PadHistory input_{};
};

}  // namespace nf::driving
