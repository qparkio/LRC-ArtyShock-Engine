#include "Car.hpp"
#include "../ai/AICar.hpp"
#include <algorithm>
#include <cmath>

namespace artyshock {
using namespace dynamics;

namespace {
constexpr float degrees=3.14159265359f/180.f;
constexpr float erp=.2f;

struct Corner {
    Vec3 mount{}, travel{}, axis{}, normal{}, crossAxis{}, steering{};
    float slip=0, angle=0, spin=0;
    float torque=0, brake=0;
    bool servo=false;
    float target=0;
    Joint* ground=nullptr;
    WallContact side{}, patch{};
};

void prepare(Corner& out,const Body& chassis,const Body& rim,const CarSuspension& axle,
             Vec3 mount,float caster,int i) {
    out.mount=chassis.rotate(mount);
    out.travel={(i%2 ? 1.f : -1.f)*axle.anti_roll,1.f,(i<2?1.f:-1.f)*axle.anti_pitch};
    out.axis=chassis.rotate(out.travel*(1.f/dot(out.travel,out.travel)));
    out.slip=dot(out.axis,rim.position-(chassis.position+out.mount));
    // The joint stores its caster axis as a normalized slope. The
    // steering angle is measured in the body frame of the chassis.
    const Vec3 casterAxis=unit(Vec3{0.f,1.f,-std::tan(caster)});
    out.normal=chassis.rotate(casterAxis);
    const Vec3 localRight=chassis.local(rim.right);
    out.angle=float(std::atan2(double(dot(localRight,{0,casterAxis.z,-casterAxis.y})),
                               double(localRight.x)));
    out.crossAxis=unit(cross(out.normal,rim.right));
    const float a=dot(out.normal,rim.right);
    const float separation=std::max(.0001f,1.f-a*a);
    out.steering=(rim.right*a-out.normal)*(1.f/separation);
    // Relative angular velocity, removing the steering contribution even
    // when the two rotation axes are not exactly perpendicular.
    out.spin=dot(rim.omega-chassis.omega,rim.right-out.normal*a)/separation;
}

void linkCorner(Island& island,Body& chassis,Body& rim,Corner& s,const CarSuspension& axle,
                float preload,float lock,float h,int index) {
    const bool rear=index>=2;
    // The stop also constrains outward velocity at exactly zero error.
    const bool under=s.angle <= -lock;
    const bool over=s.angle >= lock;
    const bool steer=rear || s.servo || under || over;
    const bool brake=s.brake>0;
    Joint& j=island.add(0,index+1,4+int(steer)+int(brake),4);
    // Free travel on the spring axis. The other two rows keep the wheel
    // centre on the suspension line, including anti-dive geometry.
    const Vec3 n=unit(s.travel);
    const float horizontal=std::sqrt(n.x*n.x+n.y*n.y);
    const Vec3 u{-n.y/horizontal,n.x/horizontal,0.f};
    const Vec3 v{-n.z*u.y,n.z*u.x,horizontal};
    const Vec3 d=rim.position-(chassis.position+s.mount);
    j.row[0].linear1=-s.axis;
    j.row[1].linear1=-chassis.rotate(u);
    j.row[2].linear1=-chassis.rotate(v);
    for(int k=0;k<3;++k) {
        Row& r=j.row[k];
        r.linear2=-r.linear1;
        r.angular1=cross(s.mount,r.linear1);
        r.target=(erp/h)*dot(r.linear1,d);
    }
    const float compressionSpeed=dot(s.axis,rim.velocity-chassis.at(s.mount));
    const float damping=compressionSpeed>0.f?axle.bump_damping:axle.rebound_damping;
    const float softness=1.f/(h*axle.spring_k+damping);
    j.row[0].softness=softness;
    const float springERP=(h*axle.spring_k)/(h*axle.spring_k+damping);
    j.row[0].target=-(preload+s.slip)*((1.f/h)*springERP);
    Row& align=j.row[3];
    align.angular1=s.crossAxis;
    align.angular2=-s.crossAxis;
    align.target=-(erp/h)*dot(s.normal,rim.right);
    int k=4;
    if(brake) {
        auto& r=j.row[k++];
        r.angular1=-rim.right;
        r.angular2=rim.right;
        r.limit(s.brake);
    }
    if(steer) {
        auto& r=j.row[k];
        r.angular1=s.steering;
        r.angular2=-s.steering;
        if(rear) r.target=-(erp/h)*s.angle;
        else if(under || over) {
            r.target=(erp/h)*((under ? -lock : lock)-s.angle);
            if(under)r.low=0; else r.high=0;
        } else {
            r.target=s.target;
            r.limit(1000.f);
        }
    }
}

void stabilizer(Body& chassis,Body& wheel,const Corner& s,float load) {
    const Vec3 push=chassis.rotate(s.travel)*load;
    wheel.force=wheel.force+push;
    // Forces are applied at world-space hardpoints, including the
    // rounding of the absolute position before computing the moment.
    const Vec3 point=chassis.position+s.mount;
    chassis.apply(-push,point-chassis.position);
}

float sensitivity(float x,float scale) {
    const float range=std::max(0.f,2.f*std::abs(x)-1.f);
    return scale*x+std::copysign((1.f-scale)*(range*range),x);
}

void makeAxles(Island& island,Car& car,Body* bodies,Corner* corners,
               const CarControlState& controls,float brake,float h) {
    auto& c=bodies[0];
    auto& a=car.model.front_susp;
    auto& b=car.model.rear_susp;
    // Take moments about the centre of mass along the sloped spring
    // axes. The two fractions are calculated separately in single precision.
    const auto& front=car.model.wheel_mount_offsets[0];
    const auto& rear=car.model.wheel_mount_offsets[2];
    const float armF=front.z-front.y*a.anti_pitch;
    const float armB=-rear.z-rear.y*b.anti_pitch;
    const float span=std::max(.1f,armB+armF);
    const float halfWeight=.5f*c.mass*9.81f;
    const float frontWeight=halfWeight*(armB/span);
    const float rearWeight=halfWeight*(armF/span);
    const float bias=b.spring_k*(corners[2].slip+corners[3].slip)*.5f/std::max(1.f,rearWeight);
    // Forward velocity is measured in the body frame, in the same
    // order as the aerodynamic calculation. The sensitivity curve is
    // applied twice and has a quadratic tail above half input.
    const float speed=c.velocity.y*c.forward.y+c.velocity.z*c.forward.z+c.velocity.x*c.forward.x;
    const float scale=1.f/(1.f+float(.05*std::abs(speed)));
    float x=controls.steer_right-controls.steer_left;
    x=sensitivity(sensitivity(x,scale),scale);
    // The outer wheel is servo-driven and the inner wheel follows it
    // through the steering linkage. The active side can change mid-turn.
    const int outer=corners[0].angle<0 ? 1 : 0;
    const float maxSteer=a.lock_angle_deg*3.14159265359f/180.f;
    const float target=maxSteer*x;
    const bool active=car.model.driveline.time>h;
    corners[outer].servo=active;
    corners[outer].target=(target-corners[outer].angle)*(720.f/a.lock_angle_deg);
    const float lock=maxSteer*a.ackerman;
    for(int start:{0,2}) {
        const auto& axle=start ? static_cast<CarSuspension&>(b) : static_cast<CarSuspension&>(a);
        const float bar=(corners[start+1].slip-corners[start].slip)*axle.sway_bar_k;
        const float load=start ? rearWeight : frontWeight;
        for(int i=start;i<=start+1;++i) {
            auto& rim=bodies[i+1];
            auto& s=corners[i];
            stabilizer(c,rim,s,i==start ? bar : -bar);
            s.brake=brake*axle.brake_torque*axle.brake_factor*(start?1.f+bias:1.f-bias);
            if(start) s.brake+=controls.handbrake*b.handbrake_torque;
            linkCorner(island,c,rim,s,axle,load/axle.spring_k,lock,h,i);
        }
        if(!start) {
            Row& tie=island.add(1,2,1,1).row[0];
            float l=active && outer==0?a.ackerman:1.f;
            float r=active && outer==1?a.ackerman:1.f;
            tie.angular1=corners[0].steering*l;
            tie.angular2=-corners[1].steering*r;
            tie.target=(erp/h)*(corners[0].angle*l-corners[1].angle*r);
        }
    }
}

void aero(Body& b,const CarModel& m) {
    // Aerodynamic forces use the dynamics library's relative force
    // transform. Match its single precision y,z,x summation order.
    auto project=[&](Vec3 axis) {
        return b.velocity.y*axis.y+b.velocity.z*axis.z+b.velocity.x*axis.x;
    };
    auto relative=[&](Vec3 v) { return b.up*v.y+b.forward*v.z+b.right*v.x; };
    const Vec3 local{project(b.right),project(b.up),project(b.forward)};
    float forward=std::max(0.f,local.z)/m.aero_ref_vel;
    forward*=forward;
    float side=local.x/m.aero_ref_vel;
    side*=std::abs(side);
    b.force=b.force+relative({-m.aero_drift_force*side,m.aero_lift_force*forward,-m.aero_drag_force*forward});
    b.torque=b.torque+relative({-m.aero_torque.x*forward,-m.aero_torque.y*side,m.aero_torque.z*side});
}

void tirePatch(Island& island,CarWheel& w,const Body& rim,Corner& s,
               int i,const PhysWorld* world,float h) {
    auto& tire=w.tire;
    const float r=tire.outer_radius;
    // Relaxation uses the last contact velocities and the current spin
    // of the wheel. Both are sampled before the new island solve.
    if(w.grounded) {
        const float u=std::abs(w.patch_forward);
        const float stretch=(w.patch_forward-s.spin*r)/tire.relaxation_long;
        const float lateral=w.patch_lateral/tire.relaxation_lat;
        w.slip_ratio=(w.slip_ratio-stretch*h)/(1.f+(u/tire.relaxation_long)*h);
        w.lateral_slip=(w.lateral_slip-lateral*h)/(1.f+(u/tire.relaxation_lat)*h);
    }
    const auto p=rim.position;
    WallContact hit{{p.x,p.y-r,p.z},{0,1,0},r-p.y};
    float surface=1.f;
    const CollisionBasis basis(rim.orientation);
    w.grounded=world ? world->tireContact(p,basis.right,basis.up,basis.forward,r,
                    .0005f*tire.width_mm,hit,surface,s.side) : hit.penetration>0;
    const Vec3 n=hit.normal;
    const float depth=hit.penetration;
    w.normal_load=0;
    if(!w.grounded) {
        w.slip_speed=0;
        return;
    }
    const Vec3 forward=cross(rim.right,n);
    const Vec3 right=cross(n,forward);
    s.patch=hit;
    w.contact_point=hit.point;
    const Vec3 arm=w.contact_point-p;
    const Vec3 v=rim.at(arm);
    w.patch_forward=dot(v,forward)+s.spin*r;
    w.patch_lateral=dot(v,right);
    // Slip events use the contact point's velocity including spin. Align
    // the tread with the direction of travel across the surface instead.
    w.slip_speed=length({dot(v,forward),w.patch_lateral,dot(v,n)});
    w.trace_right=unit(right*w.patch_forward-forward*w.patch_lateral);
    const auto grip=tire.traction(w.slip_ratio,w.lateral_slip);
    const float fx=grip.forward*surface;
    const float fy=grip.lateral*surface;
    Joint& joint=island.add(i+1,-1,1+int(fx>0)+int(fy>0)+int(tire.rolling_resistance>0),0,true);
    s.ground=&joint;
    auto& contact=joint.row[0];
    contact.linear1=n;
    contact.angular1=cross(arm,n);
    contact.target=(erp/h)*depth;
    contact.low=0;
    int k=1;
    auto friction=[&](Vec3 axis,Vec3 torque,float mu) {
        if(mu<=0)return;
        auto& row=joint.row[k++];
        row.linear1=axis;
        row.angular1=torque;
        row.limit(mu);
        row.normal=0;
    };
    friction(forward,cross(arm,forward),fx);
    friction(right,cross(arm+forward*grip.trail,right),fy);
    friction(forward,{},tire.rolling_resistance);
}
} // namespace

void Car::resetBodies() {
    bodies_={};
    torque_ready_=false;
    auto& c=bodies_[0];
    c.mass=model.chassis.mass;
    c.inertia=model.chassis.inertia;
    c.position=position;
    c.velocity=velocity;
    c.omega=angular_vel;
    c.setRotation({0,std::sin(yaw*.5f),0,std::cos(yaw*.5f)});
    model.driveline.wheel_inertia=wheel(0).rim.inertia+wheel(0).tire.inertia;
    for(int i=0;i<4;i++) {
        const auto& w=wheel(i);
        auto& b=bodies_[i+1];
        b.position=position+rotatePoint(c.orientation,model.wheel_mount_offsets[i]);
        b.setRotation(c.orientation);
        b.mass=w.rim.mass+w.tire.mass;
        const float inertia=w.rim.inertia+w.tire.inertia;
        b.inertia={inertia,inertia,inertia};
        displayed_wheels_[i]=b;
    }
}

void Car::stepRigidSubstep(float h,const CarControlState& ctrl,const PhysWorld* world,
                           AITrafficManager* traffic,float fraction,float after,const PhysicsEvents& notify) {
    auto& c=bodies_[0];
    auto& d=model.driveline;
    if(world && use_opening_geometry_)world=world->geometryAt(d.time);
    const int first=d.differential.diff_type==1 ? 0 : 2;
    Corner corners[4];
    auto inspect=[&]() {
        for(int i=0;i<4;++i) {
            const CarSuspension& axle=i<2 ? static_cast<CarSuspension&>(model.front_susp) :
                                            static_cast<CarSuspension&>(model.rear_susp);
            prepare(corners[i],c,bodies_[i+1],axle,model.wheel_mount_offsets[i],
                    i<2 ? model.front_susp.caster_deg*degrees : 0.f,i);
        }
    };
    // Torque and steering are sampled at the beginning of each interval.
    // The following tick resolves contacts against the current scene before
    // publishing the pose. This matters when an AI car moves between frames.
    Island island;
    // Interval zero primes the controls without a solver step. On each
    // real step the original dispatches the collision batch before StepBeg.
    const bool solve=torque_ready_;
    if(solve) {
        notify.send<EventPhysCollideBeg>();
        inspect();
        makeAxles(island,*this,bodies_.data(),corners,suspension_input_,service_brake_,h);
        aero(c,model);
        if(world)chassisContacts(island,*world,h,notify);
        const int count=(traffic && world) ?
            traffic->addContacts(island,bodies_.data(),*this,*world,h,fraction,notify) : 5;
        for(int i=0;i<4;++i) {
            auto& rim=bodies_[i+1];
            if(i==first || i==first+1)rim.torque=rim.right*axle_torque_;
            tirePatch(island,wheelMut(i),rim,corners[i],i,world,h);
            if(corners[i].ground) {
                const auto& hit=corners[i].patch;
                notify.contact(i+1,-1,hit,-dot(rim.at(hit.point-rim.position),hit.normal));
            }
            const auto& side=corners[i].side;
            if(side.penetration>0) {
                const float speed=island.contact(bodies_.data(),i+1,-1,side.point,side.normal,side.penetration,h);
                notify.contact(i+1,-1,side,speed);
            }
        }
        notify.send<EventPhysCollideEnd>();
        notify.send<EventPhysStepBeg>();
        island.advance(bodies_.data(),count,world?world->gravity():Vec3{0,-9.81f,0},h);
        if(traffic && world)traffic->finishStep(bodies_.data(),after);
    }
    position=c.position;
    velocity=c.velocity;
    angular_vel=c.omega;
    yaw=std::atan2(c.forward.x,c.forward.z);
    body_pitch=-std::asin(std::clamp(c.forward.y,-1.f,1.f));
    body_roll=std::atan2(c.right.y,c.up.y);
    for(int i=0;i<4;i++)displayed_wheels_[i]=bodies_[i+1];
    inspect();
    const int old_gear=d.gearbox.current_gear,old_phase=d.phase;
    const float old_rpm=d.engine.rpm_;
    suspension_input_=ctrl;
    service_brake_=d.reverse_pedals?ctrl.throttle:ctrl.brake;
    axle_torque_=d.advance(h,.5f*(corners[first].spin+corners[first+1].spin),ctrl.throttle,ctrl.brake);
    torque_ready_=true;
    just_shifted|=old_gear!=d.gearbox.current_gear;
    // The automatic neutral selector sets the gear directly. The sound
    // callbacks occur only inside the timed clutch and shift routine.
    if(old_phase!=2 && d.phase==2)sound_cues.push_back({SoundCue::Shift,old_gear,old_rpm,position});
    if(old_phase==2 && d.phase==3)
        sound_cues.push_back({SoundCue::Gear,d.gearbox.current_gear,old_rpm,position});
    is_skidding=false;
    for(int i=0;i<4;++i) {
        const auto& s=corners[i];
        auto& w=wheelMut(i);
        w.prev_compression=w.compression;
        const float spring=i<2?model.front_susp.spring_k:model.rear_susp.spring_k;
        w.compression=.25f*c.mass*9.81f/spring+s.slip;
        w.steer_angle=s.angle;
        w.spin_omega=s.spin;
        w.spin_angle+=h*w.spin_omega;
        if(s.ground)w.normal_load=std::max(0.f,dot(s.ground->row[0].linear1,s.ground->feedback));
        // Slip can start during a launch, turn, impact or locked braking.
        // Tread opacity is evaluated separately from the slip event.
        const auto* mat=world?world->roadMaterial():nullptr;
        const bool sliding=w.grounded && w.slip_speed>(mat?mat->slip_threshold:.3f);
        if(w.in_slip!=sliding) {
            w.in_slip=sliding;
            if(events) {
                auto send=[&](EventCarWheel& event) {
                    event.sender=this;
                    event.wheel=i;
                    events->broadcast(event);
                };
                if(sliding) { EventCarWheelBeginSlip event; send(event); }
                else { EventCarWheelEndSlip event; send(event); }
            }
        }
        is_skidding|=w.in_slip;
    }
    wheel_spin_angle=wheel(0).spin_angle;
    steer_angle=.5f*(wheel(0).steer_angle+wheel(1).steer_angle);
    if(solve)notify.send<EventPhysStepEnd>(true);
}

void Car::impactSound(Vec3 relativeVelocity,Vec3 normal) {
    if(std::abs(dynamics::dot(relativeVelocity,normal))>5.f)
        sound_cues.push_back({SoundCue::Contact,0,0,position});
}

void Car::chassisContacts(Island& island,const PhysWorld& world,float h,const PhysicsEvents& notify) {
    auto& c=bodies_[0];
    WallContact points[6];
    std::vector<WallContact> impacts;
    const CollisionBasis basis(c.orientation);
    const int count=world.hullContacts(c.position+basis.rotate(model.chassis.hull.origin),
        basis.right,basis.up,basis.forward,model.chassis.hull.half,points,6,
        damage.parts.empty()?nullptr:&impacts);
    for(const auto& hit:impacts) {
        const auto arm=hit.point-c.position;
        damage.hit(c.local(arm),dot(c.at(arm),hit.normal));
    }
    for(int i=0;i<count;++i) {
        const float impact=island.contact(bodies_.data(),0,-1,points[i].point,points[i].normal,points[i].penetration,h);
        notify.contact(0,-1,points[i],impact);
        impactSound(c.velocity,points[i].normal);
        if(impact>1.8f && collision_cooldown<=0.f) {
            collision_impact_speed=std::max(impact,collision_impact_speed);
            collision_cooldown=.22f;
        }
    }
}
// The brake caliper is a sibling of Wheel below WheelBase. It follows
// the suspension slider and the caster hinge, without tire spin.
Mat4 Car::wheelBaseWorldMatrix(int wheel_index) const {
    using namespace dynamics;
    const int i=wheel_index&3;
    const auto& chassis=bodies_[0];
    const auto& wheel=displayed_wheels_[i];
    const CarSuspension& axle=i<2?static_cast<const CarSuspension&>(model.front_susp):
                                    static_cast<const CarSuspension&>(model.rear_susp);
    Corner joint;
    const float caster=i<2?model.front_susp.caster_deg*degrees:0.f;
    prepare(joint,chassis,wheel,axle,model.wheel_mount_offsets[i],caster,i);
    const Vec3 axis=unit({0,1,-std::tan(caster)});
    const float half=.5f*joint.angle;
    const Vec3 v=axis*std::sin(half);
    const auto q=chassis.orientation;
    const Vec3 r{q.x,q.y,q.z};
    const Vec3 b=r*std::cos(half)+v*q.w+cross(r,v);
    Body base;
    base.position=chassis.position+joint.mount+chassis.rotate(joint.travel*joint.slip);
    base.orientation={b.x,b.y,b.z,q.w*std::cos(half)-dot(r,v)};
    return modelTransform(base);
}

} // namespace artyshock
