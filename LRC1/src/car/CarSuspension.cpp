#include "CarSuspension.hpp"
#include <algorithm>
#include <cmath>

namespace artyshock {

// Brush model. At partial slip the leading part of the footprint sticks
// while the tail slides. The aligning moment shifts the lateral contact.
CarTire::Contact CarTire::traction(float x,float y) const {
    const float px=3.f*longitudinal_grip/(stiff_long+3.f*longitudinal_grip);
    const float py=3.f*lateral_grip/stiff_lat;
    float slide=1.f;
    if(std::abs(x)<px && std::abs(y)<py) {
        const float u=(1.f-px)*x/((1.f-x)*px);
        const float v=y/((1.f-x)*py);
        slide=std::min(1.f,std::sqrt(u*u+v*v));
    }
    const float rem=(1.f-slide)*(1.f-slide);
    const float slip=slide*slide*(3.f-2.f*slide);
    float sx=lateral_grip*x, sy=longitudinal_grip*y;
    float slope=longitudinal_grip;
    const float magnitude=std::sqrt(sx*sx+sy*sy);
    if(magnitude>0) { sx/=magnitude; sy/=magnitude; slope/=magnitude; }
    float forward=0.f,lateral=0.f,moment=0.f;
    if(slide<1.f) {
        forward=(stiff_long*x/(1.f-x))*rem;
        lateral=(-stiff_lat/(1.f-x))*rem;
        moment=(-stiff_align/(1.f-x))*rem*(4.f*slide-1.f);
    }
    forward+=sx*longitudinal_grip*slip;
    const float side=sy*lateral_grip;
    lateral-=slope*lateral_grip*slip;
    moment+=9.f*stiff_align/stiff_lat*slope*lateral_grip*(slide*slide)*rem;
    return {std::abs(forward),std::abs(side),lateral!=0.f ? moment/lateral : 0.f};
}

// Static load estimate for the standalone suspension check.
float CarSuspension::normalForce(const CarWheel& wheel, const CarWheel& opposite,
                                 float dt, float chassis_mass) const {
    if (!wheel.grounded || chassis_mass <= 0.f) return 0.f;
    const float speed = (wheel.compression - wheel.prev_compression) / std::max(1e-5f, dt);
    const float damping = speed >= 0.f ? bump_damping : rebound_damping;
    const float sway = sway_bar_k * (wheel.compression - opposite.compression);
    const float load = spring_k * wheel.compression + damping * speed + sway;
    return std::clamp(load, 0.f, chassis_mass * 9.81f * 2.4f);
}

} // namespace artyshock
