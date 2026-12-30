#pragma once
#include <algorithm>
#include <cmath>

namespace artyshock {

// Log threshold-versus-intensity curves used in the two 2005 renderers.
// The photopic channel tracks the bright part of a scene faster than the
// scotopic channel. Absolute intensities are in the units of the level lights.
struct EyeAdaptation {
    float cones=.01f, rods=0.f;
    float previousCones=.01f, previousRods=0.f;
    float averageY=0.f, averageS=0.f, weight=1.f;

    void reset(bool garage) {
        *this=EyeAdaptation{};
        // The garage stores a dark-channel history of .01 even though
        // the first frame uses only the .01 photopic exposure.
        if(garage) {
            previousRods=rods=.01f;
            weight=0.f;
        }
    }

    static double photopic(double l) {
        const double x=std::log10(std::max(l,1e-8));
        return std::pow(10.,x<=-2.6 ? -.72 : x>=1.9 ? x-1.255 : std::pow(.249*x+.65,2.7)-.72);
    }
    static double scotopic(double l) {
        const double x=std::log10(std::max(l,1e-8));
        return std::pow(10.,x<=-3.94 ? -2.86 : x>=-1.44 ? x-.395 :
                            std::pow(std::max(0.,.405*x+1.6),2.18)-2.86);
    }
    static float adapt(float value,float& previous,float next,double dt,double tau,bool linear) {
        const double alpha=-std::expm1(-dt/tau);
        // Frunze integrates a constant input over each interval, MEGA
        // interpolates from the last sample to the new one.
        double out=value+(previous-value)*alpha;
        if (linear && dt>0) out+=(next-previous)*(1.-alpha*tau/dt);
        previous=next;
        return static_cast<float>(out);
    }
    void sample(float y,float s,float dt,bool garage) {
        if (!std::isfinite(y+s) || y<=0.f || s<0.f || dt<=0.f) return;
        averageY=y;
        averageS=s;
        constexpr double display=100.;
        const double base=photopic(.5*display)/display;
        const float coneTarget=static_cast<float>(base/photopic(y));
        const float rodTarget=static_cast<float>(base/scotopic(s));
        const float mix=std::max(0.f,(100.f-.25f*s)/(100.f+s));
        cones=adapt(cones,previousCones,coneTarget,dt,.1,garage);
        rods=adapt(rods,previousRods,garage ? rodTarget : mix*rodTarget,dt,.4,garage);
        weight=garage ? mix : 1.f;
    }
    float total() const { return cones+rods*weight; }
    float scotopicScale() const { return rods*weight; }
};
} // namespace artyshock
