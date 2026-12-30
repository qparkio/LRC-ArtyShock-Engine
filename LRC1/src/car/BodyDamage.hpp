#pragma once

#include "../core/Types.hpp"
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace artyshock {

// A garage chassis carries one sphere for each stock part, in body space.
// The logical damage level can exceed the number of available meshes.
class BodyDamage {
public:
    struct Part {
        std::string name;
        Vec3 center;
        float radius;
        int level=0;
        int last_mesh=0;
    };

    std::vector<Part> parts;

    void reset() {
        for(auto& p:parts) p.level=0;
    }

    void hit(Vec3 localPoint,float normalSpeed) {
        if(std::abs(normalSpeed)<=1.f)return;
        for(auto& p:parts) {
            if(p.level==2 || !(p.radius>0.f))continue;
            const auto v=p.center;
            const float dx=v.x-localPoint.x,dy=v.y-localPoint.y,dz=v.z-localPoint.z;
            if(dx*dx+dy*dy+dz*dz<=p.radius*p.radius)++p.level;
        }
    }

    int mesh(int slot) const {
        if(slot<0 || size_t(slot)>=parts.size())return 0;
        const auto& p=parts[slot];
        return std::min(p.level,p.last_mesh);
    }
};
} // namespace artyshock
