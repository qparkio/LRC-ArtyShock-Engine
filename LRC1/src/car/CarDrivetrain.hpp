#pragma once

#include "../engine/Entity.hpp"
#include <vector>

namespace artyshock {

/// Base vehicle component (TypeInfo @ 0x005a8ee8, sizeof=0x0c).
class CarModelNode : public Entity {
public:
    const char* getClassName() const override { return "CarModelNode"; }
};

/// Aerodynamic downforce / drag wing (TypeInfo @ 0x005a8bc0, sizeof=0x0c).
class CarWing : public CarModelNode {
public:
    const char* getClassName() const override { return "CarWing"; }
    float downforce_coeff = 0.0f;
};

/// Engine model (TypeInfo @ 0x005a8cf0, sizeof=0x12c, vtable @ 0x00567678).
/// Defaults match VAZ-2112 16V from ctxGlob_states.bin (180 Nm peak, 15-point curve).
class CarEngine : public CarModelNode {
public:
    const char* getClassName() const override { return "CarEngine"; }
    void update(float dt) override;

    float getRPM() const { return rpm_; }
    float evalMaxTorque(float rpm) const;      // 0x004251d0 (15-point curve interpolation)
    float evalFrictionTorque(float rpm) const; // 0x004252a0

    float throttle = 0.0f;
    float rpm_ = 850.0f;
    float idle_rpm = 800.0f;
    float clutch_rpm = 1200.0f;
    float lock_rpm = 6000.0f;
    float max_rpm = 7500.0f;
    float max_torque = 180.0f;
    float inertia = 0.09f;
    float braking_coeff = 1.5f;
    float clutch_torque_ratio = 0.0f; // offset +0x128 in original binary

    std::vector<float> curve_rpm{
        0.0f, 466.0f, 900.0f, 1466.0f, 1983.0f, 2600.0f, 3500.0f, 4466.0f,
        5133.0f, 5600.0f, 6000.0f, 6350.0f, 6650.0f, 6933.0f, 7500.0f
    };
    std::vector<float> curve_norm_torque{
        0.0f, 0.468f, 0.751f, 0.894f, 0.957f, 0.985f, 1.0f, 0.988f,
        0.971f, 0.948f, 0.9f, 0.837f, 0.76f, 0.631f, 0.0f
    };
};

/// Clutch model (TypeInfo @ 0x005a8d50, sizeof=0x1c).
class CarClutch : public CarModelNode {
public:
    const char* getClassName() const override { return "CarClutch"; }
    float engagement = 1.0f;
    float max_torque = 200.0f;
    float inertia = 0.01f;
    float time_to_clutch = 0.3f;
    float time_to_declutch = 0.4f;
};

/// Gearbox model (TypeInfo @ 0x005a8d20, sizeof=0x58).
class CarGearbox : public CarModelNode {
public:
    const char* getClassName() const override { return "CarGearbox"; }
    int current_gear = 2; // 0=R, 1=N, 2..6 = 1st..5th
    std::vector<float> gear_ratios{-3.5f, 0.0f, 3.64f, 1.95f, 1.36f, 0.94f, 0.78f};
    std::vector<float> gear_inertias{.13f,.03f,.1f,.08f,.05f,.03f,.02f};
    float final_drive = 3.7f;
    float time_to_shift = 0.2f;
    float shift_timer = 0.0f;

    float currentRatio() const;
    void shiftUp();
    void shiftDown();
};

/// Differential (TypeInfo @ 0x005a8da8, sizeof=0x18).
class CarDifferential : public CarModelNode {
public:
    const char* getClassName() const override { return "CarDifferential"; }
    int diff_type = 1; // 1 = FWD (DiffFront in Car2112)
    float inertia = .1f;
    float lock_factor = 0.f;
};

/// Complete driveline assembly (TypeInfo @ 0x005a8cc0, sizeof=0x238).
class CarDriveLine : public CarModelNode {
public:
    const char* getClassName() const override { return "CarDriveLine"; }
    CarEngine engine;
    CarClutch clutch;
    CarGearbox gearbox;
    CarDifferential differential;

    void reset();
    float advance(float h, float wheel_rate, float accelerator, float brake);
    float wheel_inertia=.35f;
    float motor=.01f, clutch_rate=0, shaft=0;
    bool reverse_pedals=false;
    int phase=0, selected=1;
    float time=0, phase_start=0;
};

} // namespace artyshock
