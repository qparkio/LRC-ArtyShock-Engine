#pragma once

#include "../core/Types.hpp"
#include <algorithm>
#include <cmath>

namespace artyshock {

// A shadow projector uses the sphere around the hierarchy's local AABB.
// Derive this box in chassis space so its size is independent of car yaw.
class ShadowBounds {
    Mat4 pose_;
    Vec3 lo_{}, hi_{};
public:
    explicit ShadowBounds(const Mat4& basis) : pose_(basis) {}

    void include(Vec3 p) {
        lo_={std::min(lo_.x,p.x),std::min(lo_.y,p.y),std::min(lo_.z,p.z)};
        hi_={std::max(hi_.x,p.x),std::max(hi_.y,p.y),std::max(hi_.z,p.z)};
    }

    void includeBox(const Mat4& pose,Vec3 center,Vec3 extents) {
        const auto* base=pose_.m;
        const auto* m=pose.m;
        auto coord=[&](int axis,float sign) {
            const float* b=base+4*axis;
            auto dotAxis=[&](int row) {
                const float* v=m+4*row;
                return b[0]*v[0]+b[1]*v[1]+b[2]*v[2];
            };
            const float x=dotAxis(0), y=dotAxis(1), z=dotAxis(2);
            const float offset=b[0]*(m[12]-base[12])+b[1]*(m[13]-base[13])+b[2]*(m[14]-base[14]);
            const float span=std::abs(x)*extents.x+std::abs(y)*extents.y+std::abs(z)*extents.z;
            return offset+x*center.x+y*center.y+z*center.z+sign*.5f*span;
        };
        include({coord(0,-1),coord(1,-1),coord(2,-1)});
        include({coord(0, 1),coord(1, 1),coord(2, 1)});
    }

    Vec3 center() const {
        const auto* m=pose_.m;
        const float x=.5f*(lo_.x+hi_.x), y=.5f*(lo_.y+hi_.y), z=.5f*(lo_.z+hi_.z);
        return {m[12]+m[0]*x+m[4]*y+m[8]*z,
                m[13]+m[1]*x+m[5]*y+m[9]*z,
                m[14]+m[2]*x+m[6]*y+m[10]*z};
    }
    float radius() const {
        const float x=hi_.x-lo_.x, y=hi_.y-lo_.y, z=hi_.z-lo_.z;
        return .5f*std::sqrt(x*x+y*y+z*z);
    }
};
} // namespace artyshock

