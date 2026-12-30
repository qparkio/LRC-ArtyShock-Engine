#include "RigidIsland.hpp"

#include "joint.h"
#include "step.h"
#include "util.h"
#include <ode/rotation.h>
#include <ode/odemath.h>
#include <cassert>

namespace artyshock::dynamics {
namespace {
Vec3 read3(const dReal* p) { return {p[0],p[1],p[2]}; }
void write3(dReal* p,Vec3 v) { p[0]=v.x; p[1]=v.y; p[2]=v.z; }

void readAxes(Body& s,const dReal* R) {
    s.right={R[0],R[4],R[8]};
    s.up={R[1],R[5],R[9]};
    s.forward={R[2],R[6],R[10]};
}

void dimensions(dxJoint* p,dxJoint::Info1* info) {
    const auto& j=*static_cast<const Joint*>(p->userdata);
    info->m=j.rows;
    info->nub=j.freeRows;
}

void equations(dxJoint* p,dxJoint::Info2* info) {
    const auto& j=*static_cast<const Joint*>(p->userdata);
    for(int i=0;i<j.rows;++i) {
        const auto& r=j.row[i];
        const int offset=i*info->rowskip;
        write3(info->J1l+offset,r.linear1);
        write3(info->J1a+offset,r.angular1);
        if (j.second>=0) {
            write3(info->J2l+offset,r.linear2);
            write3(info->J2a+offset,r.angular2);
        }
        info->c[i]=r.target;
        info->cfm[i]=r.softness;
        info->lo[i]=r.low;
        info->hi[i]=r.high;
        info->findex[i]=r.normal;
    }
}

void attach(dxJoint& j,int side,dxBody& b) {
    j.node[side].body=&b;
    auto& link=j.node[1-side];
    link.joint=&j;
    link.next=b.firstjoint;
    b.firstjoint=&link;
}
} // namespace

void Body::setRotation(Quat q) {
    orientation=q;
    dQuaternion rot{q.w,q.x,q.y,q.z};
    dMatrix3 axes;
    dQtoR(rot,axes);
    readAxes(*this,axes);
}

Joint& Island::add(int first,int second,int rows,int freeRows,bool measure) {
    assert(count<maxJoints && rows>0 && rows<=6 && freeRows>=0 && freeRows<=rows);
    Joint& j=joints[count++];
    j.first=first;
    j.second=second;
    j.rows=rows;
    j.freeRows=freeRows;
    j.measure=measure;
    return j;
}

float Island::contact(const Body* bodies,int first,int second,Vec3 point,Vec3 normal,float depth,float dt) {
    const Vec3 arm=point-bodies[first].position;
    const Vec3 otherArm=second>=0 ? point-bodies[second].position : Vec3{};
    dVector3 n{},tangent{},bitangent{};
    write3(n,normal);
    dPlaneSpace(n,tangent,bitangent);
    const Vec3 axes[3]={normal,read3(tangent),read3(bitangent)};
    auto& j=add(first,second,3,0);
    for(int k=0;k<3;++k) {
        Row& r=j.row[k];
        r.linear1=axes[k];
        r.angular1=cross(arm,axes[k]);
        if(second>=0) {
            r.linear2=-axes[k];
            r.angular2=cross(otherArm,r.linear2);
        }
        if(!k) {
            r.target=(.2f/dt)*depth;
            r.low=0;
        } else {
            r.limit(.8f);
            r.normal=0;
        }
    }
    const auto other=second>=0 ? bodies[second].at(otherArm) : Vec3{};
    return dot(other-bodies[first].at(arm),normal);
}

void Island::advance(Body* bodies,int n,Vec3 gravity,float dt) {
    assert(n>0 && n<=maxBodies && count<=maxJoints && dt>0);
    static dxJoint::Vtable table{sizeof(dxJoint),nullptr,dimensions,equations,0};
    dxWorld world{};
    dxBody objects[maxBodies]{};
    dxJoint links[maxJoints]{};
    dJointFeedback feedback[maxJoints]{};
    world.global_erp=.2f;
    world.global_cfm=.00001f;
    world.nb=n;
    world.nj=count;
    write3(world.gravity,gravity);
    for(int i=0;i<n;++i) {
        const auto& s=bodies[i];
        auto& b=objects[i];
        b.world=&world;
        b.next=world.firstbody;
        world.firstbody=&b;
        b.mass.mass=s.mass;
        b.invMass=1.f/s.mass;
        b.mass.I[0]=s.inertia.x;
        b.mass.I[5]=s.inertia.y;
        b.mass.I[10]=s.inertia.z;
        // ODE inverts the inertia tensor by Cholesky factorisation.
        // On a diagonal tensor the forward and back substitutions reduce
        // to two divisions, retaining the original single-precision steps.
        auto inverse=[](float v) {
            const float root=std::sqrt(v);
            return (1.f/root)/root;
        };
        b.invI[0]=inverse(s.inertia.x);
        b.invI[5]=inverse(s.inertia.y);
        b.invI[10]=inverse(s.inertia.z);
        write3(b.pos,s.position);
        write3(b.lvel,s.velocity);
        write3(b.avel,s.omega);
        write3(b.facc,s.force);
        write3(b.tacc,s.torque);
        b.q[0]=s.orientation.w;
        b.q[1]=s.orientation.x;
        b.q[2]=s.orientation.y;
        b.q[3]=s.orientation.z;
        dQtoR(b.q,b.R);
    }
    for(int i=0;i<count;++i) {
        auto& s=joints[i];
        assert(s.first>=0 && s.first<n && s.second<n && s.first!=s.second);
        auto& j=links[i];
        j.world=&world;
        j.next=world.firstjoint;
        world.firstjoint=&j;
        j.userdata=&s;
        j.vtable=&table;
        if(s.measure)j.feedback=&feedback[i];
        attach(j,0,objects[s.first]);
        if(s.second>=0)attach(j,1,objects[s.second]);
    }
    dxProcessIslands(&world,dt,dInternalStepIsland);
    for(int i=0;i<n;++i) {
        auto& s=bodies[i];
        const auto& b=objects[i];
        s.position=read3(b.pos);
        s.velocity=read3(b.lvel);
        s.omega=read3(b.avel);
        s.orientation={b.q[1],b.q[2],b.q[3],b.q[0]};
        readAxes(s,b.R);
        s.force=s.torque={};
    }
    for(int i=0;i<count;++i)if(joints[i].measure)joints[i].feedback=read3(feedback[i].f1);
}
} // namespace artyshock::dynamics
