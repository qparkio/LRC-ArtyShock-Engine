#pragma once

#include "CarDrivetrain.hpp"

namespace artyshock {

/// Rim geometry & mass (TypeInfo @ 0x005a9074, sizeof=0x18).
class CarRim : public CarModelNode {
public:
    const char* getClassName() const override { return "CarRim"; }
    float mass = 25.0f;
    float inertia = 0.3f;
    float diameter_inch = 18.0f;
};

/// Tire contact & Pacejka-like grip params (TypeInfo @ 0x005a9100, sizeof=0x4c).
class CarTire : public CarModelNode {
public:
    const char* getClassName() const override { return "CarTire"; }
    float mass = 5.0f;
    float outer_radius = 0.30f;
    float width_mm = 225.0f;
    float height_mm = 70.0f;
    float inertia = .05f;
    float rolling_resistance = 0.015f;
    float longitudinal_grip = 1.0f;
    float lateral_grip = 1.2f;
    float stiff_long = 30.0f;
    float stiff_lat = 15.0f;
    float stiff_align = .1f;
    float relaxation_long = .091f;
    float relaxation_lat = .91f;
    struct Contact {
        float forward, lateral, trail;
    };
    Contact traction(float longitudinal, float lateral) const;
};

/// Wheel assembly (TypeInfo @ 0x005a90d0, sizeof=0x200, vtable @ 0x00567564).
class CarWheel : public CarModelNode {
public:
    const char* getClassName() const override { return "CarWheel"; }
    CarRim rim;
    CarTire tire;
    float steer_angle = 0.0f;
    float spin_angle = 0.0f;
    float spin_omega = 0.0f;
    float compression = 0.0f;
    float prev_compression = 0.0f;
    float normal_load = 0.0f;
    float slip_ratio = 0.0f;
    float lateral_slip = 0.f;
    float patch_forward=0, patch_lateral=0;
    Vec3 contact_point{}, trace_right{};
    float slip_speed=0;
    float trace_opacity=0, trace_v=0;
    bool grounded = false;
    bool in_slip = false;
    bool has_prev_skid = false;
    Vec3 prev_skid_left{};
    Vec3 prev_skid_right{};
};

/// Base suspension (TypeInfo @ 0x005a8f40, sizeof=0x460).
/// Defaults match Car2112 SuspFront/SuspRear in ctxGlob_states.bin.
class CarSuspension : public CarModelNode {
public:
    const char* getClassName() const override { return "CarSuspension"; }
    float spring_k = 30000.0f;
    float bump_damping = 8000.0f;
    float rebound_damping = 8000.0f;
    float sway_bar_k = 15000.0f;
    float travel = 0.20f;
    float ref_wheel_radius = 0.30f;
    float brake_torque = 800.0f;
    float brake_factor = 1.f;
    float anti_pitch = .1f, anti_roll = .1f;
    CarWheel left_wheel;
    CarWheel right_wheel;
    float droop() const { return travel * .42f; }
    float normalForce(const CarWheel& wheel, const CarWheel& opposite,
                      float dt, float chassis_mass) const;

};

/// Front steerable suspension (TypeInfo @ 0x005a8f98, sizeof=0x480).
class CarSuspFront : public CarSuspension {
public:
    const char* getClassName() const override { return "CarSuspFront"; }
    float lock_angle_deg = 35.0f;
    float ackerman = 1.2f;
    float caster_deg = 3.0f;
};

/// Rear suspension (TypeInfo @ 0x005a8fc8, sizeof=0x464).
class CarSuspRear : public CarSuspension {
public:
    const char* getClassName() const override { return "CarSuspRear"; }
    float handbrake_torque = 1000.0f;
};

} // namespace artyshock
