#pragma once

#include "../core/Types.hpp"
#include <array>
#include <cmath>
#include <limits>

namespace artyshock::dynamics {

inline Vec3 operator+(Vec3 a,Vec3 b) { return {a.x+b.x,a.y+b.y,a.z+b.z}; }
inline Vec3 operator-(Vec3 a,Vec3 b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
inline Vec3 operator-(Vec3 a) { return {-a.x,-a.y,-a.z}; }
inline Vec3 operator*(Vec3 a,float x) { return {a.x*x,a.y*x,a.z*x}; }
inline float dot(Vec3 a,Vec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
inline Vec3 cross(Vec3 a,Vec3 b) {
    return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
}
inline float length(Vec3 v) { return std::sqrt(dot(v,v)); }
inline Vec3 unit(Vec3 v) {
    float q=length(v);
    return q>1.e-7f ? v*(1.f/q) : Vec3{};
}

// Model transforms operate on homogeneous quaternions. Use the same
// vector products as a transform composition, before conversion to the
// rotation matrix used by the constraint solver.
inline Vec3 rotatePoint(Quat q,Vec3 p) {
    const Vec3 v{q.x,q.y,q.z};
    const float ww=q.w*q.w;
    const Vec3 a=cross(v,p);
    return (p*ww+v*dot(v,p)+a*(2.f*q.w)+cross(v,a))*(1.f/(dot(v,v)+ww));
}

struct CollisionBasis {
    Vec3 right, up, forward;
    explicit CollisionBasis(Quat q) {
        // The entity transform normalizes the quaternion on construction.
        // The collider then builds its own matrix from that quaternion.
        const float k=1.f/std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);
        q.x*=k; q.y*=k; q.z*=k; q.w*=k;
        const float f=2.f/(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);
        const float x=q.x*f,y=q.y*f,z=q.z*f;
        right={1.f-y*q.y-z*q.z,q.x*y+q.w*z,q.x*z-q.w*y};
        up={q.x*y-q.w*z,1.f-x*q.x-z*q.z,q.y*z+q.w*x};
        forward={q.x*z+q.w*y,q.y*z-q.w*x,1.f-x*q.x-y*q.y};
    }
    Vec3 rotate(Vec3 v) const { return right*v.x+up*v.y+forward*v.z; }
};

struct Body {
    float mass=1;
    Vec3 inertia{1,1,1};
    Vec3 position{},velocity{},omega{},force{},torque{};
    Quat orientation{};
    Vec3 right{1,0,0}, up{0,1,0}, forward{0,0,1};
    void setRotation(Quat q);
    Vec3 rotate(Vec3 v) const { return right*v.x+up*v.y+forward*v.z; }
    Vec3 local(Vec3 v) const { return {dot(right,v),dot(up,v),dot(forward,v)}; }
    Vec3 at(Vec3 offset) const { return velocity+cross(omega,offset); }
    void apply(Vec3 f,Vec3 offset) {
        force=force+f;
        torque=torque+cross(offset,f);
    }
};

// One scalar constraint on the relative velocities of two bodies.
// A friction row uses its normal row as a multiplier for the bounds.
struct Row {
    Vec3 linear1{}, angular1{}, linear2{}, angular2{};
    float target=0, softness=.00001f;
    float low=-std::numeric_limits<float>::max();
    float high=std::numeric_limits<float>::max();
    int normal=-1;
    void limit(float magnitude) { low=-magnitude; high=magnitude; }
};

struct Joint {
    int first,second,rows,freeRows;
    std::array<Row,6> row;
    Vec3 feedback;
    bool measure;
};

struct Island {
    // 5 bodies for the player, plus the 15-car ambient pool in Frunze.
    static constexpr int maxBodies=20;
    static constexpr int maxJoints=19+10*(maxBodies-5);
    int count=0;
    std::array<Joint,maxJoints> joints;
    Joint& add(int first,int second,int rows,int freeRows,bool measure=false);
    float contact(const Body* bodies,int first,int second,Vec3 point,Vec3 normal,float depth,float dt);
    void advance(Body* bodies,int n,Vec3 gravity,float dt);
};
} // namespace artyshock::dynamics
