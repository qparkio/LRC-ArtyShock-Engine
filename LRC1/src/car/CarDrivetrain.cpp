#include "CarDrivetrain.hpp"
#include <algorithm>
#include <cmath>

namespace artyshock {

// Reconstructed from CarEngine::update @ 0x00425170
void CarEngine::update(float dt) {
    float t_max = evalMaxTorque(rpm_);
    float t_min = evalFrictionTorque(rpm_);
    clutch_torque_ratio = t_max>t_min ? -t_min/(t_max-t_min) : 0.0f;

    float net_torque = t_min + throttle * (t_max - t_min);
    float angular_accel = net_torque / std::max(inertia, 0.03f);
    rpm_ = std::clamp(rpm_ + angular_accel * dt * (60.0f / 6.2831853f), idle_rpm, max_rpm);
}

float CarEngine::evalMaxTorque(float rpm) const {
    if (curve_rpm.size() >= 2 && curve_rpm.size() == curve_norm_torque.size()) {
        if (rpm <= curve_rpm.front()) return max_torque * curve_norm_torque.front();
        if (rpm >= curve_rpm.back())  return 0.0f;
        for (size_t i = 0; i + 1 < curve_rpm.size(); ++i) {
            if (rpm >= curve_rpm[i] && rpm <= curve_rpm[i + 1]) {
                float span = std::max(1.0f, curve_rpm[i + 1] - curve_rpm[i]);
                float t = (rpm - curve_rpm[i]) / span;
                float norm = curve_norm_torque[i] + t * (curve_norm_torque[i + 1] - curve_norm_torque[i]);
                return max_torque * norm;
            }
        }
    }
    float x = (rpm - 3500.0f) / 3200.0f;
    return std::max(30.0f, max_torque * (1.0f - 0.55f * x * x));
}

float CarEngine::evalFrictionTorque(float rpm) const {
    return -braking_coeff * rpm / 60.f;
}

float CarGearbox::currentRatio() const {
    if (current_gear < 0 || static_cast<size_t>(current_gear) >= gear_ratios.size()) return 0.0f;
    return gear_ratios[static_cast<size_t>(current_gear)] * final_drive;
}

void CarGearbox::shiftUp() {
    if (static_cast<size_t>(current_gear + 1) < gear_ratios.size()) {
        ++current_gear;
        shift_timer = time_to_shift;
    }
}

void CarGearbox::shiftDown() {
    if (current_gear > 0) {
        --current_gear;
        shift_timer = time_to_shift;
    }
}

// The demo multiplies in single precision before dividing by 2*pi.
static float motorRpm(float rate) {
    return static_cast<float>(double(rate*60.f)/6.283185307179586);
}

void CarDriveLine::reset() {
    gearbox.current_gear=selected=1;
    gearbox.shift_timer=0;
    phase=0;
    time=phase_start=0;
    motor=.01f;
    shaft=clutch_rate=0;
    engine.rpm_=motorRpm(motor);
    engine.throttle=0;
    const float low=engine.evalFrictionTorque(engine.idle_rpm);
    const float high=engine.evalMaxTorque(engine.idle_rpm);
    engine.clutch_torque_ratio=high>low ? -low/(high-low) : 0.f;
    reverse_pedals=false;
    clutch.engagement=0;
}

// Solve the engine, clutch and front differential together. Rates are in
// radians per second. The output is the torque on each driven wheel.
float CarDriveLine::advance(float h,float wheel_rate,float accelerator,float brake) {
    constexpr float rpm=9.549296586f;
    if(time==0.f) { time=h; return 0.f; }
    const float rev=motorRpm(motor);
    const float lever=reverse_pedals ? brake : accelerator;
    const float stop=reverse_pedals ? accelerator : brake;
    const float throttle=rev<=engine.idle_rpm ?
        engine.clutch_torque_ratio+(1-engine.clutch_torque_ratio)*lever : lever;
    engine.throttle=throttle;
    const float loss=engine.evalFrictionTorque(rev);
    float torque=loss+(engine.evalMaxTorque(rev)-loss)*throttle;
    float pressure=std::clamp((rev-engine.idle_rpm)/
        std::max(1.f,engine.clutch_rpm-engine.idle_rpm),0.f,1.f);

    auto& g=gearbox;
    int& index=g.current_gear;
    if(!phase) {
        if(pressure<.01f && std::abs(shaft)<.01f) {
            if(index!=1) index=1;
            else if(stop>.5f) reverse_pedals=!reverse_pedals;
        }
        if(index==1 && throttle>.5f) index=reverse_pedals?0:2;
        if(index>=2) {
            int target=index;
            auto shiftRate=[&](int i) {
                return engine.lock_rpm/(rpm*g.gear_ratios[i]*g.final_drive);
            };
            if(size_t(index+1)<g.gear_ratios.size() && shaft>shiftRate(index) && throttle>.1f)
                target=index+1;
            else if(index>2 && shaft<shiftRate(index-1) && throttle<.1f)
                target=index-1;
            if(index!=target) {
                phase=1;
                selected=target;
                phase_start=time;
            }
        }
    }

    // Timed automatic selector. The initial N to D/R selection above
    // preserves the shaft offset until the first completed gear change.
    if(phase) {
        torque=0;
        if(phase==1) {
            const float t=time-phase_start;
            if(t<clutch.time_to_declutch) pressure*=1.f-t/clutch.time_to_declutch;
            else {
                pressure=0;
                phase=2;
                phase_start+=clutch.time_to_declutch;
            }
        }
        if(phase==2 && time-phase_start>=g.time_to_shift) {
            phase=3;
            phase_start+=g.time_to_shift;
            index=selected;
            clutch_rate=g.currentRatio()*shaft;
        }
        if(phase==3) {
            const float t=time-phase_start;
            if(t<clutch.time_to_clutch) pressure*=t/clutch.time_to_clutch;
            else phase=0;
        }
    }
    time+=h;
    clutch.engagement=pressure;
    const float cap=clutch.max_torque*pressure;
    const float gearInertia=size_t(index)<g.gear_inertias.size() ? g.gear_inertias[index] : .1f;
    const float ratio=g.currentRatio();
    const float ie=engine.inertia;
    const float ic=clutch.inertia;
    const float iw=wheel_inertia;
    // Equivalent inertia at the axle. Keep the order of the single
    // precision products, including the division by the integration step.
    const float ratio2=ratio*ratio;
    const float axle=gearInertia*(g.final_drive*g.final_drive)+ic*ratio2+differential.inertia;
    const float rotated=axle+2.f*iw;
    const float mismatch=shaft-wheel_rate;
    const float delta=motor-clutch_rate;
    const float request=ratio==0 ? (delta*ie/h+torque)*ic/(ie+ic) :
        (ie*axle*delta/h+torque*rotated+2.f*iw*ie*ratio*mismatch/h)/(ratio2*ie+rotated);
    const float transmitted=std::clamp(request,-cap,cap);
    const float perWheel=(transmitted*ratio+mismatch*axle/h)*iw/rotated;
    const float shaft_accel=(transmitted*ratio-2.f*perWheel)/axle;
    motor+=h*((torque-transmitted)/ie);
    clutch_rate+=h*(ratio==0 ? transmitted/ic :
        ratio2*(transmitted-2.f*perWheel/ratio)/axle);
    shaft+=h*shaft_accel;
    engine.rpm_=motorRpm(motor);
    return perWheel;
}

} // namespace artyshock
