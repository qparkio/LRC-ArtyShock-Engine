#pragma once

#include "../engine/SceneGraph.hpp"
#include <algorithm>
#include <cmath>

namespace artyshock {

// A shape is expressed in a body-local coordinate system. A static level
// instead supplies the translation of a sector and the tree from its mesh.
struct GeomShape : RefCounted {
    Vec3 origin{};
};
struct GeomBSP final : GeomShape {
    std::shared_ptr<const GeoBsp> bsp;
    std::vector<uint32_t> faces;
    Vec3 low{1.e20f,1.e20f,1.e20f}, high{-1.e20f,-1.e20f,-1.e20f};
    bool overlaps(Vec3 lo,Vec3 hi) const {
        return low.x<=hi.x && high.x>=lo.x && low.z<=hi.z && high.z>=lo.z &&
               low.y<=hi.y && high.y>=lo.y;
    }
};
struct GeomConvex : GeomShape {
    virtual float supportDistance(Vec3 localNormal) const=0;
};
struct GeomBox final : GeomConvex {
    Vec3 half{.9f,.6f,2.1f};
    float supportDistance(Vec3 n) const override {
        return std::abs(n.x)*half.x+std::abs(n.y)*half.y+std::abs(n.z)*half.z;
    }
    void fit(Vec3 offset,const GeoMeshData& mesh) {
        const auto c=mesh.bbox_center,e=mesh.bbox_extents;
        origin={offset.x+c.x,offset.y+c.y,offset.z+c.z};
        half={.5f*e.x,.5f*e.y,.5f*e.z};
    }
};
struct GeomSphere final : GeomConvex {
    float radius;
    explicit GeomSphere(float r=1.f):radius(r) {}
    float supportDistance(Vec3 n) const override {
        return radius*std::sqrt(n.x*n.x+n.y*n.y+n.z*n.z);
    }
};
struct GeomTrimSphere final : GeomConvex {
    // The local Z axis runs along the axle. Width is the distance from
    // the centre plane to either of the two flat sidewalls.
    float radius,halfWidth,shoulder;
    explicit GeomTrimSphere(float r=1.f,float w=.5f)
        :radius(r),halfWidth(w),shoulder(std::sqrt(std::max(0.f,r*r-w*w))) {}
    float supportDistance(Vec3 n) const override {
        return supportDistance(n,std::sqrt(n.x*n.x+n.y*n.y+n.z*n.z));
    }
    float supportDistance(Vec3 n,float span) const {
        const float along=std::abs(n.z);
        if(along*radius<=halfWidth*span)return radius*span;
        return along*halfWidth+shoulder*std::sqrt(n.x*n.x+n.y*n.y);
    }
};
} // namespace artyshock
