#pragma once

#include "CarSuspension.hpp"
#include "BodyDamage.hpp"
#include "../engine/InputDInput.hpp"
#include "../engine/SceneGraph.hpp"
#include "../physics/PhysWorld.hpp"
#include "../physics/RigidIsland.hpp"
#include <array>
#include <vector>

namespace artyshock {

class CarChassis final : public CarModelNode {
public:
    const char* getClassName() const override { return "CarChassis"; }
    float mass=1050.f;
    Vec3 inertia{1500.f,2000.f,525.f};
    Vec3 mesh_offset{0,.11f,0};
    GeomBox hull;
    CarChassis() { hull.origin={0,.2f,0}; }
};

class CarModel : public CarModelNode {
public:
    const char* getClassName() const override { return "CarModel"; }
    CarDriveLine driveline;
    CarSuspFront front_susp;
    CarSuspRear rear_susp;
    CarWing wing;

    CarChassis chassis;
    float aero_ref_vel = 35.1f;
    float aero_lift_force = -1000.0f;
    float aero_drag_force = 521.0f;
    float aero_drift_force = 0.f;
    Vec3 aero_torque{-264,499,498};

    // Exact node offsets from Geo2112 in ctxGlob_states.bin
    std::array<Vec3, 4> wheel_mount_offsets{{
        {-0.74f, -0.35f,  1.32f}, // SuspFL
        { 0.74f, -0.35f,  1.32f}, // SuspFR
        {-0.74f, -0.35f, -1.17f}, // SuspRL
        { 0.74f, -0.35f, -1.17f}  // SuspRR
    }};

    struct CameraMount {
        Mat4 transform;
        float fov_x, z_near, z_far;
    };
    std::vector<CameraMount> onboard_cameras;
    Vec3 geometry_origin{};

    /// Parses exact Car2112 ParamNode physics parameters from ctxGlob_states.bin.
    bool loadFromCar2112States(const std::vector<uint8_t>& states_bin,
                               const EntityStateSlice& slice);

    /// Applies exact Chassis & SuspFL/FR/RL/RR node offsets from Geo2112 scene tree.
    void applyGeoHierarchy(const StateSceneNode& root);
};

class CarCamera : public Entity {
public:
    const char* getClassName() const override { return "CarCamera"; }
    enum class Mode { Orbit, Onboard, Fixed, Chase };
    Mode mode = Mode::Chase;
    size_t locator = 0;
    Vec3 eye{0.0f, 15.0f, -10.0f};
    Vec3 target{0.0f, 14.0f, 10.0f};
    Vec3 right{1,0,0}, up{0,1,0}, forward{0,0,1};
    float distance = 5.f;
    float fly_yaw = 0.0f;
    float fly_pitch = -.3f;

    void cycleMode(size_t locator_count);
    const char* modeName() const;
};

class CarHUD : public Entity {
public:
    const char* getClassName() const override { return "CarHUD"; }
    float speed_kmh = 0.0f;
    float rpm = 0.0f;
    int gear = 1; // 0=R, 1=N, 2=1st..6=5th
    std::array<std::string,5> images{"tacho","speedo","needle","shift0","shift1"};
    const char* gearLabel() const;
};

class WheelTrace : public Entity {
public:
    const char* getClassName() const override { return "WheelTrace"; }
    uint32_t limit=10000,fade=2000;
    std::string material="wrtace";
    float tile_width=.25f,u_min=0,u_alt=.5f;
    static constexpr float half_width=.1f;
    static constexpr float lift=.031f;
    static constexpr float repeat_distance=.2f;
};

/// Playable VAZ-2110/2112 6-DOF rigid-body vehicle entity (TypeInfo @ 0x005a8b10, sizeof=0x164).
class AITrafficManager;
class Car : public Entity {
    friend class DriveArchive;
    friend class StockSave;
    static Mat4 modelTransform(const dynamics::Body&,Vec3 offset={});
    Ptr<CarCamera> camera_owner_;
    Ptr<CarHUD> hud_owner_;
public:
    explicit Car(Ptr<CarCamera> mounted={},Ptr<CarHUD> dash={})
        :camera_owner_(mounted?std::move(mounted):Ptr<CarCamera>(new CarCamera)),
         hud_owner_(dash?std::move(dash):Ptr<CarHUD>(new CarHUD)),
         camera(*camera_owner_),hud(*hud_owner_) {}
    Car(const Car&)=delete;
    Car& operator=(const Car&)=delete;
    EntityMng* events=nullptr;
    const char* getClassName() const override { return "Car"; }

    void resetAt(const Vec3& spawn_pos, float heading_rad = 0.0f);
    void spawnAtLocator(const Vec3& locator, float heading, bool garage, const Vec3& initial_eye);
    void stepVehicle(float dt, const CarControlState& ctrl, const PhysWorld* world,
                     AITrafficManager* traffic=nullptr);
    void updateCamera(float dt, const CarControlState& ctrl);

    /// Resolves 3D capsule/OBB collision against another traffic vehicle.
    bool collideWithTrafficCar(const Vec3& other_pos, float other_yaw,
                               float other_half_w, float other_half_l,
                               const Vec3& other_vel);

    const dynamics::Body& wheelBody(size_t i) const { return displayed_wheels_.at(i); }
    const CarControlState& pedalAxes() const { return axes_; }
    int turnLamp() const { return indicator_on_ ? direction_ : 0; }
    // A one-second timer saturation is still a presentation but not
    // a one-second catch-up step for the vehicle solver.
    static float vehicleInterval(float dt) { return dt>=1.f ? 0.f : std::max(dt,0.f); }
    float nextInterval(float dt) const { return (frame_time_+vehicleInterval(dt))-frame_time_; }
    const dynamics::Body& chassisBody() const { return bodies_[0]; }
    Mat4 chassisWorldMatrix() const;
    Mat4 wheelWorldMatrix(int wheel_index) const; // 0=FL, 1=FR, 2=RL, 3=RR
    Mat4 wheelBaseWorldMatrix(int wheel_index) const;
    const CarWheel& wheel(int wheel_index) const;
    CarWheel& wheelMut(int wheel_index);

    CarModel model;
    BodyDamage damage;
    CarCamera& camera;
    struct CameraView {
        Vec3 forward, up;
        float fov_x, z_near, z_far;
    };
    CameraView cameraView(float default_fov) const;
    CarHUD& hud;

    // 6-DOF Rigid-body state
    Vec3 position{540.0f, 13.5f, 1140.0f};
    Vec3 velocity{};
    Vec3 angular_vel{}; // (pitch_rate, yaw_rate, roll_rate)
    float yaw = 0.0f;
    float body_pitch = 0.0f;
    float body_roll = 0.0f;

    float forward_speed = 0.0f;
    float lateral_speed = 0.0f;
    float steer_angle = 0.0f;
    float wheel_spin_angle = 0.0f;

    struct SoundCue {
        enum Kind { Shift, Gear, Contact } kind;
        int gear;
        float rpm;
        Vec3 position;
    };
    // Preserve the order of multiple contacts and shifts in a single frame.
    std::vector<SoundCue> sound_cues;
    void impactSound(Vec3 relativeVelocity,Vec3 normal);
    bool is_skidding = false;
    bool just_shifted = false;
    float collision_impact_speed = 0.0f; // > 0 on frame of wall/traffic collision
    float collision_cooldown = 0.0f;
    bool loaded_authentic_params = false;

private:
    int direction_=0;
    bool indicator_on_=false;
    float indicator_time_=0;
    float frame_time_=0;
    float physics_time_=0, solved_time_=0;
    CarControlState pending_{}, axes_{}, suspension_input_{};
    bool torque_ready_=false;
    float axle_torque_=0, service_brake_=0;
    std::array<dynamics::Body,dynamics::Island::maxBodies> bodies_{};
    std::array<dynamics::Body,4> displayed_wheels_{};
    bool use_opening_geometry_=false;
    bool garage_launch_=false;
    void resetBodies();
    void chassisContacts(dynamics::Island& island,const PhysWorld& world,float h,const PhysicsEvents& notify);
    void stepRigidSubstep(float h, const CarControlState& ctrl, const PhysWorld* world,
                          AITrafficManager* traffic,float fraction,float after,const PhysicsEvents& notify);
};

} // namespace artyshock
