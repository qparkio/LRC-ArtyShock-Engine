#include "Car.hpp"
#include "../core/ParamNode.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>

namespace artyshock {
namespace {

uint32_t rd_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

void applySuspBranch(const ParsedParamBranch& b, CarSuspension& s) {
    s.spring_k         = b.getFloat("SuspSpring", s.spring_k);
    s.bump_damping     = b.getFloat("SuspBumpDamping", s.bump_damping);
    s.rebound_damping  = b.getFloat("SuspReboundDamping", s.rebound_damping);
    s.sway_bar_k       = b.getFloat("SwayBarSpring", s.sway_bar_k);
    s.travel           = b.getFloat("BumpStopLimit", s.travel);
    s.ref_wheel_radius = b.getFloat("RefWheelRadius", s.ref_wheel_radius);
    s.brake_torque     = b.getFloat("BrakeTorque", s.brake_torque);

    s.brake_factor = b.getFloat("BrakeFactor",s.brake_factor);
    s.anti_pitch = b.getFloat("AntiPitch",s.anti_pitch);
    s.anti_roll = b.getFloat("AntiRoll",s.anti_roll);
    auto applyWheel = [&](const ParsedParamBranch* wb, CarWheel& w) {
        if (!wb) return;
        if (const auto* rb = wb->child("Rim")) {
            w.rim.mass = rb->getFloat("Mass",w.rim.mass);
            w.rim.inertia = rb->getFloat("Inertia",w.rim.inertia);
            w.rim.diameter_inch = rb->getFloat("Diameter",w.rim.diameter_inch);
        }
        if (const auto* tb = wb->child("Tire")) {
            w.tire.inertia = tb->getFloat("Inertia",w.tire.inertia);
            w.tire.mass               = tb->getFloat("Mass", w.tire.mass);
            w.tire.width_mm           = tb->getFloat("Width", w.tire.width_mm);
            w.tire.height_mm         = tb->getFloat("Height", w.tire.height_mm);
            w.tire.rolling_resistance = tb->getFloat("FrictRoll", w.tire.rolling_resistance);
            w.tire.longitudinal_grip  = tb->getFloat("FrictLong", w.tire.longitudinal_grip);
            w.tire.lateral_grip       = tb->getFloat("FrictLat", w.tire.lateral_grip);
            w.tire.stiff_long         = tb->getFloat("StiffLong", w.tire.stiff_long);
            w.tire.stiff_lat          = tb->getFloat("StiffLat", w.tire.stiff_lat);
            w.tire.stiff_align        = tb->getFloat("StiffAlign", w.tire.stiff_align);
            w.tire.relaxation_long    = tb->getFloat("RelaxLong", w.tire.relaxation_long);
            w.tire.relaxation_lat     = tb->getFloat("RelaxLat", w.tire.relaxation_lat);
        }
        // The Height property in both archives is expressed in millimetres.
        const float radius = w.rim.diameter_inch*.0127f + w.tire.height_mm*.001f;
        w.tire.outer_radius = radius > .1f && radius < .8f ? radius : s.ref_wheel_radius;
    };
    applyWheel(b.child("WheelLeft"),  s.left_wheel);
    applyWheel(b.child("WheelRight"), s.right_wheel);
    s.ref_wheel_radius = .5f*(s.left_wheel.tire.outer_radius+s.right_wheel.tire.outer_radius);
}

} // namespace

bool CarModel::loadFromCar2112States(const std::vector<uint8_t>& states_bin,
                                     const EntityStateSlice& slice) {
    if (slice.state_offsets.empty() || slice.end_offset > states_bin.size()) return false;
    size_t start = slice.state_offsets.front().second;
    size_t end   = slice.end_offset;
    const uint8_t* buf = states_bin.data();

    // Locate "\x04phys" root ParamNode inside Car2112 state slice
    static const uint8_t sig[5] = {0x04, 'p', 'h', 'y', 's'};
    size_t found = end;
    for (size_t i = start; i + 9 <= end; ++i) {
        if (std::memcmp(buf + i, sig, 5) == 0 && (rd_u32(buf + i + 5) & 0x10000000u) != 0) {
            found = i;
            break;
        }
    }
    if (found == end) return false;

    size_t pos = found + 5;
    uint32_t root_cnt = rd_u32(buf + pos);
    pos += 4;

    ParsedParamBranch phys;
    if (!parseParamBranchBody(buf, end, pos, "phys", root_cnt, phys, 0)) return false;

    if (const auto* ch = phys.child("Chassis")) {
        chassis.mass    = ch->getFloat("Mass", chassis.mass);
        aero_ref_vel    = ch->getFloat("AeroRefWindVel", aero_ref_vel);
        aero_lift_force = ch->getFloat("AeroLiftForce", aero_lift_force);
        aero_drag_force = ch->getFloat("AeroDragForce", aero_drag_force);
        aero_drift_force= ch->getFloat("AeroDriftForce",aero_drift_force);
        aero_torque.x=ch->getFloat("AeroPitchTorque",aero_torque.x);
        aero_torque.y=ch->getFloat("AeroYawTorque",aero_torque.y);
        aero_torque.z=ch->getFloat("AeroRollTorque",aero_torque.z);
        auto it_in = ch->attrs.find("Inertia");
        if (it_in != ch->attrs.end() && it_in->second.size() >= 3) {
            chassis.inertia = {
                it_in->second[0].f32_val,
                it_in->second[1].f32_val,
                it_in->second[2].f32_val
            };
        }
        if (const auto* sf = ch->child("SuspFront")) {
            applySuspBranch(*sf, front_susp);
            front_susp.lock_angle_deg = sf->getFloat("LockAngle", front_susp.lock_angle_deg);
            front_susp.ackerman       = sf->getFloat("Ackerman", front_susp.ackerman);
            front_susp.caster_deg     = sf->getFloat("CasterAngle", front_susp.caster_deg);
        }
        if (const auto* sr = ch->child("SuspRear")) {
            applySuspBranch(*sr, rear_susp);
            rear_susp.handbrake_torque = sr->getFloat("HandBrakeTorque", rear_susp.handbrake_torque);
        }
    }

    if (const auto* dl = phys.child("DriveLine")) {
        if (const auto* eng = dl->child("Engine")) {
            driveline.engine.max_torque    = eng->getFloat("MaxTorque", driveline.engine.max_torque);
            driveline.engine.inertia       = eng->getFloat("Inertia", driveline.engine.inertia);
            driveline.engine.braking_coeff = eng->getFloat("BrakingCoeff", driveline.engine.braking_coeff);
            driveline.engine.idle_rpm      = eng->getFloat("IdleRPM", driveline.engine.idle_rpm);
            driveline.engine.clutch_rpm    = eng->getFloat("ClutchRPM", driveline.engine.clutch_rpm);
            driveline.engine.lock_rpm      = eng->getFloat("LockRPM", driveline.engine.lock_rpm);

            auto it_r = eng->attrs.find("PointRPM");
            auto it_t = eng->attrs.find("PointNTorque");
            if (it_r != eng->attrs.end() && it_t != eng->attrs.end() &&
                it_r->second.size() >= 2 && it_r->second.size() == it_t->second.size()) {
                driveline.engine.curve_rpm.clear();
                driveline.engine.curve_norm_torque.clear();
                for (size_t i = 0; i < it_r->second.size(); ++i) {
                    driveline.engine.curve_rpm.push_back(it_r->second[i].f32_val);
                    driveline.engine.curve_norm_torque.push_back(it_t->second[i].f32_val);
                }
                driveline.engine.max_rpm = driveline.engine.curve_rpm.back();
            }
        }
        if (const auto* cl = dl->child("Clutch")) {
            driveline.clutch.max_torque       = cl->getFloat("MaxTorque", driveline.clutch.max_torque);
            driveline.clutch.inertia          = cl->getFloat("Inertia", driveline.clutch.inertia);
            driveline.clutch.time_to_clutch   = cl->getFloat("Time2Clutch", driveline.clutch.time_to_clutch);
            driveline.clutch.time_to_declutch = cl->getFloat("Time2Declutch", driveline.clutch.time_to_declutch);
        }
        if (const auto* gb = dl->child("Gearbox")) {
            driveline.gearbox.time_to_shift = gb->getFloat("Time2Shift", driveline.gearbox.time_to_shift);
            auto it_j = gb->attrs.find("Inertia");
            if (it_j!=gb->attrs.end() && it_j->second.size()>=3) {
                driveline.gearbox.gear_inertias.clear();
                for (const auto& pv : it_j->second) driveline.gearbox.gear_inertias.push_back(pv.f32_val);
            }
            auto it_rat = gb->attrs.find("Ratio");
            if (it_rat != gb->attrs.end() && it_rat->second.size() >= 3) {
                driveline.gearbox.gear_ratios.clear();
                for (const auto& pv : it_rat->second) {
                    driveline.gearbox.gear_ratios.push_back(pv.f32_val);
                }
            }
        }
        if (const auto* df = dl->child("DiffFront")) {
            driveline.differential.inertia=df->getFloat("Inertia",driveline.differential.inertia);
            driveline.differential.diff_type = static_cast<int>(df->getFloat("Type", 1.0f));
            driveline.gearbox.final_drive    = df->getFloat("Ratio", driveline.gearbox.final_drive);
        }
    }
    return true;
}

void CarModel::applyGeoHierarchy(const StateSceneNode& root) {
    onboard_cameras.clear();
    for (const auto& ch : root.children) {
        std::string low = ch.name;
        for (char& c : low) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        Vec3 t{ch.local_matrix.m[12], ch.local_matrix.m[13], ch.local_matrix.m[14]};
        if (low == "chassis" || low == "body") {
            chassis.mesh_offset = t;
        } else if (low == "suspfl") {
            wheel_mount_offsets[0] = t;
        } else if (low == "suspfr") {
            wheel_mount_offsets[1] = t;
        } else if (low == "susprl") {
            wheel_mount_offsets[2] = t;
        } else if (low == "susprr") {
            wheel_mount_offsets[3] = t;
        } else if (ch.class_name=="Camera" && ch.tag1=="staticCamera") {
            onboard_cameras.push_back({ch.local_matrix,ch.cam_fov_x,ch.cam_near,ch.cam_far});
        }
    }

    // Geo2112 stores nodes in model space. Physics uses the axle midpoint
    // and a different vertical centre for each of the two collision hulls.
    geometry_origin={};
    for (const auto& m : wheel_mount_offsets) {
        geometry_origin.x+=m.x*.25f;
        geometry_origin.z+=m.z*.25f;
    }
    const float axle_drop = wheel_mount_offsets[0].y>0 ? .20706096f : .18962187f;
    // Wheel locators on either side are not quite symmetric. Each pair
    // defines one axle pivot and a track width for the two constraints.
    for (int i : {0,2}) {
        auto& l=wheel_mount_offsets[i];
        auto& r=wheel_mount_offsets[i+1];
        const float span=.5f*(r.x-l.x);
        l.x=geometry_origin.x-span;
        r.x=geometry_origin.x+span;
        l.y=r.y=.5f*(l.y+r.y);
        l.z=r.z=.5f*(l.z+r.z);
    }
    geometry_origin.y=wheel_mount_offsets[0].y+axle_drop;
    auto rebase=[&](Vec3& p) {
        p.x-=geometry_origin.x;
        p.y-=geometry_origin.y;
        p.z-=geometry_origin.z;
    };
    rebase(chassis.mesh_offset);
    for(auto& m:wheel_mount_offsets)rebase(m);
    for(auto& mount:onboard_cameras) {
        auto& mat=mount.transform;
        mat.m[12]-=geometry_origin.x;
        mat.m[13]-=geometry_origin.y;
        mat.m[14]-=geometry_origin.z;
    }
}

const char* CarCamera::modeName() const {
    switch (mode) {
    case Mode::Fixed:   return "Fixed";
    case Mode::Chase:   return "Chase";
    case Mode::Orbit:   return "Orbit";
    case Mode::Onboard: return "Onboard";
    }
    return "Chase";
}

void CarCamera::cycleMode(size_t count) {
    if (mode == Mode::Fixed) mode=Mode::Chase;
    else if (mode == Mode::Chase) mode=Mode::Orbit;
    else if (mode == Mode::Orbit && count) {
        locator=0;
        mode=Mode::Onboard;
    } else if (mode != Mode::Onboard || ++locator>=count) mode=Mode::Fixed;
}

const char* CarHUD::gearLabel() const {
    static const char* labels[] = {"R", "N", "1", "2", "3", "4", "5"};
    if (gear < 0 || gear > 6) return "?";
    return labels[gear];
}

const CarWheel& Car::wheel(int idx) const {
    switch (idx & 3) {
    case 0: return model.front_susp.left_wheel;
    case 1: return model.front_susp.right_wheel;
    case 2: return model.rear_susp.left_wheel;
    default: return model.rear_susp.right_wheel;
    }
}

CarWheel& Car::wheelMut(int idx) {
    switch (idx & 3) {
    case 0: return model.front_susp.left_wheel;
    case 1: return model.front_susp.right_wheel;
    case 2: return model.rear_susp.left_wheel;
    default: return model.rear_susp.right_wheel;
    }
}

void Car::resetAt(const Vec3& spawn_pos, float heading_rad) {
    // Engine spawn points are 0.35 m above the road. Put the springs near
    // static sag so spawning/resetting does not introduce a vertical impulse.
    float ride_height = 0.0f;
    for (int i = 0; i < 4; ++i) {
        const auto& susp = i < 2 ? static_cast<const CarSuspension&>(model.front_susp)
                                 : static_cast<const CarSuspension&>(model.rear_susp);
        float sag = (0.25f * model.chassis.mass * 9.81f) / std::max(1.0f, susp.spring_k);
        ride_height += 0.25f * (susp.ref_wheel_radius - model.wheel_mount_offsets[i].y
                                  + susp.droop() - sag);
    }
    sound_cues.clear();
    damage.reset();
    direction_=0;
    indicator_on_=false;
    indicator_time_=0;
    frame_time_=physics_time_=solved_time_=0;
    pending_=axes_={};
    garage_launch_=false;
    use_opening_geometry_=false;
    position = {spawn_pos.x, spawn_pos.y - 0.35f + ride_height, spawn_pos.z};
    velocity = {};
    angular_vel = {};
    yaw = heading_rad;
    body_pitch = 0.0f;
    body_roll = 0.0f;
    forward_speed = 0.0f;
    lateral_speed = 0.0f;
    steer_angle = 0.0f;
    is_skidding = false;
    collision_impact_speed = 0.0f;
    collision_cooldown = 0.0f;
    just_shifted = false;
    wheel_spin_angle = 0.0f;
    model.driveline.reset();
    hud.speed_kmh = 0.0f;
    hud.gear = model.driveline.gearbox.current_gear;
    hud.rpm = model.driveline.engine.rpm_;

    for (int i = 0; i < 4; ++i) {
        auto& w = wheelMut(i);
        float k = i < 2 ? model.front_susp.spring_k : model.rear_susp.spring_k;
        w.compression = (0.25f * model.chassis.mass * 9.81f) / std::max(1.0f, k);
        w.prev_compression = w.compression;
        w.normal_load = 0.0f;
        w.grounded = false;
        w.contact_point = {};
        w.steer_angle = 0.0f;
        w.spin_angle = 0.0f;
        w.spin_omega = 0.0f;
        w.patch_forward=w.patch_lateral=0;
        w.lateral_slip = w.slip_ratio = 0.0f;
        w.in_slip = false;
        w.has_prev_skid = false;
        w.prev_skid_left=w.prev_skid_right=w.trace_right={};
        w.trace_opacity=w.trace_v=w.slip_speed=0;
    }

    resetBodies();
    float sx = std::sin(yaw);
    float cz = std::cos(yaw);
    camera.mode = CarCamera::Mode::Chase;
    camera.eye = {position.x - sx * camera.distance, position.y+2.f, position.z - cz * camera.distance};
    camera.fly_yaw=0.f;
    camera.fly_pitch=-.3f;
    updateCamera(0.f,{});
}

void Car::spawnAtLocator(const Vec3& locator,float heading,bool garage,const Vec3& initial_eye) {
    resetAt(locator, heading);
    position=locator;
    for (int i=0;i<4;++i) {
        auto& w=wheelMut(i);
        w.compression=w.prev_compression=0;
    }
    garage_launch_=garage;
    use_opening_geometry_=!garage;
    resetBodies();
    camera.mode=garage ? CarCamera::Mode::Chase : CarCamera::Mode::Fixed;
    camera.eye=initial_eye;
    if (!garage) camera.fly_pitch=0.f;
    updateCamera(0.f,{});
}

void Car::stepVehicle(float dt, const CarControlState& ctrl, const PhysWorld* world,
                      AITrafficManager* traffic) {
    sound_cues.clear();
    just_shifted = false;
    collision_impact_speed = 0.0f;
    if (collision_cooldown > 0.0f) collision_cooldown = std::max(0.0f, collision_cooldown - dt);

    if (ctrl.toggle_camera) {
        camera.cycleMode(model.onboard_cameras.size());
        if (camera.mode==CarCamera::Mode::Orbit) camera.fly_pitch=-.3f;
    }

    // The simulation consumes the previous poll. The camera button, by
    // contrast, affects the view at this presentation immediately.
    const float h=world ? world->fixedStep() : .005f;
    // A step starts at the beginning of its interval. The legacy clock
    // accumulates steps in single precision, including the first at t=0.
    const float prior=static_cast<float>(frame_time_);
    frame_time_+=vehicleInterval(dt);
    const float span=std::max(.000001f,float(frame_time_)-prior);
    PhysicsEvents frame{events,world,prior,frame_time_,frame_time_-prior};
    frame.send<EventPhysFrameBeg>();
    bool first=true;
    // A tick whose start equals the presentation time is due as well.
    while (physics_time_<=frame_time_) {
        const PhysicsEvents tick{events,world,solved_time_,physics_time_,h};
        solved_time_=physics_time_;
        physics_time_+=h;
        auto slew=[h](float& x,float y) {
            if (x!=y) x=std::clamp(x+std::copysign(h/.3f,y-x),0.f,1.f);
        };
        slew(axes_.throttle,pending_.throttle);
        slew(axes_.brake,pending_.brake);
        slew(axes_.steer_left,pending_.steer_left);
        slew(axes_.steer_right,pending_.steer_right);
        slew(axes_.handbrake,pending_.handbrake);
        // The first step sees the newly published lane pose. Further
        // steps within that frame interpolate the surrounding traffic.
        const float fraction=first ? 1.f : (physics_time_-2*h-prior)/span;
        const float after=(physics_time_-h-prior)/span;
        stepRigidSubstep(h,axes_,world,traffic,fraction,after,tick);
        first=false;
    }
    frame.send<EventPhysFrameEnd>();
    // The stalk in the city demo follows the filtered steering axis.
    // The first half-second starts when steering crosses the dead band.
    const float steering=axes_.steer_right-axes_.steer_left;
    const int direction=steering>.1f ? 1 : (steering<-.1f ? -1 : 0);
    if(direction!=direction_) {
        direction_=direction;
        indicator_on_=direction!=0;
        indicator_time_=frame_time_;
    } else if(direction && frame_time_>indicator_time_+.5f) {
        indicator_on_=!indicator_on_;
        indicator_time_=frame_time_;
    }
    // Keep the 5 ms interval representable in long-running sessions.
    if (frame_time_>=64.) {
        frame_time_-=64.;
        physics_time_-=64.f;
        solved_time_-=64.f;
        if(direction_)indicator_time_-=64.f;
    }
    pending_=ctrl;
    forward_speed=velocity.x*std::sin(yaw)+velocity.z*std::cos(yaw);
    lateral_speed=velocity.x*std::cos(yaw)-velocity.z*std::sin(yaw);
    hud.speed_kmh = std::sqrt(velocity.x * velocity.x + velocity.z * velocity.z) * 3.6f;
    hud.rpm = model.driveline.engine.rpm_;
    hud.gear = model.driveline.gearbox.current_gear;

    updateCamera(dt, ctrl);
}

bool Car::collideWithTrafficCar(const Vec3& other_pos, float other_yaw,
                                float other_half_w, float other_half_l,
                                const Vec3& other_vel) {
    float dx = position.x - other_pos.x;
    float dy = position.y - other_pos.y;
    float dz = position.z - other_pos.z;
    if (std::abs(dy) > 2.2f) return false;

    // Separating-axis test on both oriented footprints. A centre-distance
    // check based on the widths misses nose-to-tail impacts by several metres.
    const float car_w = 0.86f, car_l = 2.05f;
    const float co = std::cos(other_yaw), so = std::sin(other_yaw);
    const float cp = std::cos(yaw), sp = std::sin(yaw);
    const Vec3 axes[4] = {{cp,0,-sp}, {sp,0,cp}, {co,0,-so}, {so,0,co}};
    auto project = [](const Vec3& a, const Vec3& b) { return a.x*b.x + a.z*b.z; };
    float pen = 1e9f;
    Vec3 n_world{};
    for (const Vec3& axis : axes) {
        float radius = car_w * std::abs(project(axes[0], axis)) +
                       car_l * std::abs(project(axes[1], axis)) +
                       other_half_w * std::abs(project(axes[2], axis)) +
                       other_half_l * std::abs(project(axes[3], axis));
        float distance = axis.x * dx + axis.z * dz;
        float overlap = radius - std::abs(distance);
        if (overlap <= 0.0f) return false;
        if (overlap < pen) {
            pen = overlap;
            float sign = distance < 0 ? -1.0f : 1.0f;
            n_world = {sign * axis.x, 0.0f, sign * axis.z};
        }
    }

    for (auto& b:bodies_) {
        b.position.x+=n_world.x*pen;
        b.position.z+=n_world.z*pen;
    }
    for (auto& b:displayed_wheels_) {
        b.position.x+=n_world.x*pen;
        b.position.z+=n_world.z*pen;
    }
    position.x += n_world.x * pen;
    position.z += n_world.z * pen;

    Vec3 rvel{velocity.x - other_vel.x, 0.0f, velocity.z - other_vel.z};
    float rvn = rvel.x * n_world.x + rvel.z * n_world.z;
    if (rvn < 0.0f) {
        float impact = -rvn;
        if (impact > 1.5f && collision_cooldown <= 0.0f) {
            collision_impact_speed = std::max(collision_impact_speed, impact);
            collision_cooldown = 0.22f;
        }
        float j = -(1.0f + 0.35f) * rvn * 0.72f;
        bodies_[0].velocity.x+=n_world.x*j;
        bodies_[0].velocity.z+=n_world.z*j;
        velocity.x += n_world.x * j;
        velocity.z += n_world.z * j;
        float moment = (dx * n_world.z - dz * n_world.x) * 0.12f * impact;
        angular_vel.y = std::clamp(angular_vel.y + moment, -3.5f, 3.5f);
        bodies_[0].omega.y=angular_vel.y;
    }
    return true;
}

Car::CameraView Car::cameraView(float default_fov) const {
    // The local Geo2112 matrix is scaled and mirrored. Keep that transform
    // for the traffic controller, but rebuild the drawing axes from the
    // forward direction and world up. Each camera has its own lens.
    using namespace dynamics;
    CameraView view{camera.forward,camera.up,default_fov,.30f,6000.f};
    if (camera.mode==CarCamera::Mode::Onboard && camera.locator<model.onboard_cameras.size()) {
        const auto& mount=model.onboard_cameras[camera.locator];
        view.forward=unit(camera.forward);
        const Vec3 right=cross({0,1,0},view.forward);
        view.up=length(right)>1.e-6f ? cross(view.forward,unit(right)) : unit(camera.up);
        if (mount.fov_x>0 && mount.fov_x<3.141593f) view.fov_x=mount.fov_x;
        if (mount.z_near>0 && mount.z_far>mount.z_near && std::isfinite(mount.z_far)) {
            view.z_near=mount.z_near;
            view.z_far=mount.z_far;
        }
    }
    return view;
}

void Car::updateCamera(float dt, const CarControlState& ctrl) {
    using Mode=CarCamera::Mode;
    using namespace dynamics;
    camera.up={0,1,0};
    if (camera.mode==Mode::Fixed || camera.mode==Mode::Orbit) {
        const float speed=dt*18.f;
        camera.fly_yaw += ctrl.fly_yaw * 1.9f * dt;
        camera.fly_pitch = std::clamp(camera.fly_pitch + ctrl.fly_pitch*1.5f*dt,-1.45f,1.45f);
        const float sy=std::sin(camera.fly_yaw), cy=std::cos(camera.fly_yaw);
        const float sp=std::sin(camera.fly_pitch), cp=std::cos(camera.fly_pitch);
        const Vec3 dir{sy*cp,sp,cy*cp};
        camera.forward=dir;
        camera.right={cy,0,-sy};
        camera.up={-sy*sp,cp,-cy*sp};
        if (camera.mode==Mode::Orbit) {
            camera.target=position;
            camera.eye={position.x-camera.distance*dir.x,position.y-camera.distance*dir.y,
                        position.z-camera.distance*dir.z};
        } else {
            auto& e=camera.eye;
            e.x+=speed*(dir.x*ctrl.fly_fwd+cy*ctrl.fly_right);
            e.z+=speed*(dir.z*ctrl.fly_fwd-sy*ctrl.fly_right);
            e.y+=speed*(dir.y*ctrl.fly_fwd+ctrl.fly_up);
            camera.target={e.x+dir.x*10,e.y+dir.y*10,e.z+dir.z*10};
        }
    } else if (camera.mode==Mode::Onboard && camera.locator<model.onboard_cameras.size()) {
        auto body=chassisWorldMatrix();
        body.m[12]=position.x;
        body.m[13]=position.y;
        body.m[14]=position.z;
        const auto m=multiplyMat4(model.onboard_cameras[camera.locator].transform,body);
        camera.eye={m.m[12],m.m[13],m.m[14]};
        camera.target={camera.eye.x+10*m.m[8],camera.eye.y+10*m.m[9],camera.eye.z+10*m.m[10]};
        camera.right={m.m[0],m.m[1],m.m[2]};
        camera.up={m.m[4],m.m[5],m.m[6]};
        camera.forward={m.m[8],m.m[9],m.m[10]};
    } else {
        // The chase controller reuses the translation of the previous
        // inverse view. Rounding the orbit to an analytic horizontal
        // radius produces a noticeable drift when the car reverses.
        camera.target=position+Vec3{0,1,0};
        Vec3 offset=camera.eye-camera.target;
        offset.y=0;
        if (length(offset)<1.e-5f) offset={-std::sin(yaw),0,-std::cos(yaw)};
        offset=unit(offset);
        offset.y=.2f;
        offset=unit(offset);
        const Vec3 eye=camera.target+offset*camera.distance;
        const Vec3 forward=unit(-offset);
        const Vec3 up=unit(camera.up-forward*dot(forward,camera.up));
        const Vec3 right=cross(up,forward);
        const Vec3 view{dot(eye,right),dot(eye,up),dot(eye,forward)};
        camera.eye=right*view.x+up*view.y+forward*view.z;
        camera.forward=forward;
        camera.right=right;
        camera.up=up;
    }
}

// Render matrices are published from the normalized entity quaternion.
// Going through Euler angles changes the on-board view and the transforms
// of the reflective body panels, particularly on banked roads.
Mat4 Car::modelTransform(const dynamics::Body& body,Vec3 offset) {
    using namespace dynamics;
    const CollisionBasis basis(body.orientation);
    const Vec3 origin=body.position+basis.rotate(offset);
    Mat4 m{};
    m.m[0]=basis.right.x; m.m[1]=basis.right.y; m.m[2]=basis.right.z;
    m.m[4]=basis.up.x; m.m[5]=basis.up.y; m.m[6]=basis.up.z;
    m.m[8]=basis.forward.x; m.m[9]=basis.forward.y; m.m[10]=basis.forward.z;
    m.m[12]=origin.x; m.m[13]=origin.y; m.m[14]=origin.z;
    return m;
}

Mat4 Car::chassisWorldMatrix() const {
    return modelTransform(bodies_[0],model.chassis.mesh_offset);
}

Mat4 Car::wheelWorldMatrix(int wheel_index) const {
    return modelTransform(displayed_wheels_[wheel_index&3]);
}

} // namespace artyshock
