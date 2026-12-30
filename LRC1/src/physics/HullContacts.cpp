#include "PhysWorld.hpp"
#include "RigidIsland.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace artyshock {
using namespace dynamics;
namespace {
constexpr float coplanar=1.e-4f;
constexpr Vec3 basis[3]={{1,0,0},{0,1,0},{0,0,1}};
float component(Vec3 p,int i) { return i==0?p.x:i==1?p.y:p.z; }
void setComponent(Vec3& p,int i,float x) {
    if(i==0)p.x=x;
    else if(i==1)p.y=x;
    else p.z=x;
}

struct Box {
    Vec3 p, axis[3];
    float extent[3];

    Vec3 local(Vec3 v) const {
        return {dot(v,axis[0]),dot(v,axis[1]),dot(v,axis[2])};
    }
    Vec3 world(Vec3 v) const {
        return axis[0]*v.x+axis[1]*v.y+axis[2]*v.z;
    }
    float radius(Vec3 n) const {
        return std::abs(dot(axis[0],n))*extent[0]+std::abs(dot(axis[1],n))*extent[1]+
               std::abs(dot(axis[2],n))*extent[2];
    }
    float support(Vec3 n) const {
        return std::abs(n.x)*extent[0]+std::abs(n.y)*extent[1]+std::abs(n.z)*extent[2];
    }
};

// A contact manifold belongs to a single triangle. Keep the penetrating
// feature of that triangle and compare it with the other candidate faces.
struct Contacts {
    WallContact* data;
    int maxCount;
    std::vector<WallContact>* surfaceHits;
    int count=0;
    float depth=0;
};

struct Polygon {
    Vec3 v[12];
    int count=0;
    void append(Vec3 p) {
        for(int i=0;i<count;++i)if(dot(v[i]-p,v[i]-p)<1.e-12f)return;
        if(count<12)v[count++]=p;
    }
    void clip(Vec3 n,float d) {
        Polygon next{};
        for(int i=0;i<count;++i) {
            Vec3 a=v[i],b=v[(i+1)%count];
            float x=dot(n,a)-d, y=dot(n,b)-d;
            if(x<=0)next.append(a);
            if((x<0 && y>0)||(x>0 && y<0))next.append(a+(b-a)*(x/(x-y)));
        }
        *this=next;
    }
};

// Separating-axis tests take place in the coordinate system of the
// collision box. The least translation may belong to a face or to a
// pair of edges. Those cases give different contact points and moments.
struct BoxTriangle {
    const Box& box;
    Vec3 v[3];
    Vec3 normal{};
    float depth=1.e10f;
    int axle=-1,edge=-1;
    Polygon points{};

    bool test(Vec3 axis,int k,int e,float distance=0) {
        const float sq=dot(axis,axis);
        if(sq<coplanar)return true;
        const float r=box.support(axis);
        float low=distance,high=distance;
        if(e>=0) {
            // The edge is perpendicular to this axis. Both endpoints
            // have the same projection, so use the first one and the
            // opposite vertex. Re-projecting the second endpoint lets
            // round-off change which impulse wins at a wall or kerb.
            const float edgeProjection=dot(v[e],axis);
            const float opposite=dot(v[(e+2)%3],axis);
            low=std::min(edgeProjection,opposite);
            high=std::max(edgeProjection,opposite);
        } else if(k>=0) {
            const float a=dot(v[0],axis),b=dot(v[1],axis),c=dot(v[2],axis);
            low=std::min({a,b,c});
            high=std::max({a,b,c});
        }
        const float positive=r+high;
        const float negative=r-low;
        if(positive<=0 || negative<=0)return false;
        const float d=std::min(positive,negative);
        // Prefer a stable face contact for nearly parallel edges.
        const float biased=e<0 ? d : d*1.05f;
        if(biased*biased<depth*depth*sq) {
            const float scale=1.f/std::sqrt(sq);
            normal=axis*(positive<negative?scale:-scale);
            depth=d*scale;
            axle=k;
            edge=e;
        }
        return true;
    }

    // Closest point of the supporting box edge to the triangle edge.
    void edgePair() {
        const Vec3 a=v[edge],d=v[(edge+1)%3]-a;
        Vec3 base{};
        for(int k=0;k<3;++k)if(k!=axle)
            setComponent(base,k,std::copysign(box.extent[k],-component(normal,k)));
        Vec3 ortho=d;
        setComponent(ortho,axle,0);
        const float denom=dot(ortho,ortho);
        if(denom<1.e-10f)return;
        const float t=dot(ortho,base-a)/denom;
        const float along=component(a+d*t,axle);
        if(t<0 || t>1 || std::abs(along)>box.extent[axle])return;
        setComponent(base,axle,along);
        points.append(base);
    }

    void boxFace() {
        const float h=box.extent[axle];
        for(auto p:v) {
            if(dot(normal,p)+h>=depth-coplanar) {
                setComponent(p,axle,-component(normal,axle)*h);
                points.append(p);
            }
        }
        for(int k=0;k<3 && points.count;++k)if(k!=axle) {
            points.clip(basis[k],box.extent[k]);
            points.clip(-basis[k],box.extent[k]);
            // The clipping plane fixes this coordinate exactly. Avoid a
            // round-off overshoot on a long triangle against a short face.
            for(int j=0;j<points.count;++j) {
                auto& q=points.v[j];
                setComponent(q,k,std::clamp(component(q,k),-box.extent[k],box.extent[k]));
            }
        }
    }

    // Project the point, edge or face supporting the box into the
    // triangle's prism. Parallel edges can yield several contacts.
    void triangleFace() {
        Vec3 p{};
        int free[2]{},n=0;
        for(int k=0;k<3;++k) {
            const float a=component(normal,k);
            if(std::abs(a)<=coplanar && n<2) free[n++]=k;
            else setComponent(p,k,std::copysign(box.extent[k],-a));
        }
        if(!n) {
            points.append(p);
            return;
        }
        if(n==1) {
            // Intersect the projected triangle with the supporting edge.
            // Retaining the near-zero component of the face normal would
            // shift the contact along the edge by depth times that component.
            const int axis=free[0],x=(axis+1)%3,y=(axis+2)%3;
            auto proj=[&](Vec3 e) {
                return component(e,x)*component(normal,y)-component(e,y)*component(normal,x);
            };
            float lo=std::numeric_limits<float>::max(),hi=-lo;
            for(int i=0;i<3;++i) {
                const auto a=v[i]-p,b=v[(i+1)%3]-p;
                const float f=proj(a),g=proj(b);
                if((f>0 && g>0) || (f<0 && g<0) || f==g)continue;
                const float t=(component(a,axis)*g-component(b,axis)*f)/(g-f);
                lo=std::min(lo,t);
                hi=std::max(hi,t);
            }
            lo=std::max(lo,-box.extent[axis]);
            hi=std::min(hi,box.extent[axis]);
            if(hi>=lo) {
                setComponent(p,axis,lo);points.append(p);
                setComponent(p,axis,hi);points.append(p);
            }
            return;
        }
        const Vec3 u=basis[free[0]]*box.extent[free[0]];
        const Vec3 w=basis[free[1]]*box.extent[free[1]];
        points.append(p-u-w);
        points.append(p+u-w);
        points.append(p+u+w);
        points.append(p-u+w);
        for(int i=0;i<3 && points.count;++i) {
            const auto a=v[i];
            auto side=cross(v[(i+1)%3]-a,normal);
            if(dot(side,v[(i+2)%3]-a)>0)side=-side;
            points.clip(side,dot(side,a));
        }
    }

    void find(Contacts& out,Vec3 plane,float distance) {
        for(int k=0;k<3;++k)
            if(!test(basis[k],k,-1))return;
        for(int e=0;e<3;++e) {
            const auto d=v[(e+1)%3]-v[e];
            for(int k=0;k<3;++k)
                if(!test(cross(basis[k],d),k,e))return;
        }
        if(!test(plane,-1,-1,distance) || (!out.surfaceHits && depth<out.depth))return;
        if(edge>=0)edgePair();
        else if(axle>=0)boxFace();
        else triangleFace();
        // Each colliding face reports its first contact to the garage
        // damage model. Only the winning manifold goes to the solver.
        if(out.surfaceHits && points.count)
            out.surfaceHits->push_back({box.p+box.world(points.v[0]),box.world(normal),depth});
        if(depth<out.depth)return;
        // Shared vertices can appear in both an end cap and the side
        // of a fixture. Resolve an exact tie with the fuller manifold.
        if(!points.count || (depth==out.depth && points.count<=out.count))return;
        out.count=std::min(points.count,out.maxCount);
        out.depth=depth;
        const auto n=box.world(normal);
        for(int i=0;i<out.count;++i)
            out.data[i]={box.p+box.world(points.v[i]),n,depth};
    }
};

} // namespace

int vehicleContacts(const Body& a,Vec3 offsetA,Vec3 halfA,
                    const Body& b,Vec3 offsetB,Vec3 halfB,
                    WallContact* contacts,int capacity) {
    if (capacity<=0) return 0;
    const CollisionBasis ta(a.orientation), tb(b.orientation);
    const Vec3 origin=a.position+ta.rotate(offsetA);
    const Vec3 other=b.position+tb.rotate(offsetB);
    const float limit=length(halfA)+length(halfB);
    if(dot(origin-other,origin-other)>limit*limit)return 0;

    // Project the second shape into the first one's local frame. Compose the
    // inverse transforms before the SAT tests, retaining the two separately
    // projected translations even when both world coordinates are large.
    auto local=[&](Vec3 v){return Vec3{dot(ta.right,v),dot(ta.up,v),dot(ta.forward,v)};};
    const Box boxes[2]={
        {{},{basis[0],basis[1],basis[2]},{halfA.x,halfA.y,halfA.z}},
        {local(other)-local(origin),{local(tb.right),local(tb.up),local(tb.forward)},
            {halfB.x,halfB.y,halfB.z}}
    };
    const Box& second=boxes[1];
    const Vec3 delta=second.p;
    float depth=1.e10f;
    Vec3 normal{},otherNormal{};
    int face=-1,ia=-1,ib=-1;
    auto test=[&](Vec3 first,Vec3 next,int side,int i,int j) {
        const float sq=side<0 ? dot(first,first) : 1.f;
        if(sq<coplanar)return true;
        const float projection=dot(delta,first);
        const float gap=boxes[0].support(first)+second.support(next)-std::abs(projection);
        if(gap<0)return false;
        if(gap*gap<depth*depth*sq) {
            const float scale=1.f/std::sqrt(sq);
            const float sign=projection>0 ? -scale : scale;
            depth=gap*scale;
            normal=first*sign;
            otherNormal=next*sign;
            face=side;
            ia=i;
            ib=j;
        }
        return true;
    };
    for(int i=0;i<3;++i)
        if(!test(basis[i],second.local(basis[i]),0,i,-1))return 0;
    for(int j=0;j<3;++j)
        if(!test(second.axis[j],basis[j],1,j,-1))return 0;
    for(int i=0;i<3;++i)for(int j=0;j<3;++j) {
        if(!test(cross(basis[i],second.axis[j]),cross(second.local(basis[i]),basis[j]),-1,i,j))
            return 0;
    }
    const auto worldNormal=ta.rotate(normal);
    if(face<0) {
        // The support edge on the second box intersects the plane through
        // the first edge spanned by that edge and the separating normal.
        Vec3 p{},q{};
        for(int i=0;i<3;++i) {
            if(i!=ia)setComponent(p,i,std::copysign(boxes[0].extent[i],-component(normal,i)));
            if(i!=ib)setComponent(q,i,std::copysign(second.extent[i],component(otherNormal,i)));
        }
        const Vec3 half=basis[ib]*second.extent[ib];
        const Vec3 low=second.world(q-half)+delta-p;
        const Vec3 high=second.world(q+half)+delta-p;
        const int u=(ia+1)%3,v=(ia+2)%3;
        auto proj=[&](Vec3 e) {
            return component(e,u)*component(normal,v)-component(e,v)*component(normal,u);
        };
        const float lo=proj(low),hi=proj(high);
        if(lo*hi>0 || hi==lo)return 0;
        const float t=component(low,ia)-(component(high,ia)-component(low,ia))*lo/(hi-lo);
        if(std::abs(t)>boxes[0].extent[ia])return 0;
        setComponent(p,ia,t);
        contacts[0]={origin+ta.rotate(p),worldNormal,depth};
        return 1;
    }

    // Clip the opposing support vertex, edge or face against the
    // reference face, and project the retained points to the second box.
    const Box& ref=boxes[face];
    const Box& incident=boxes[1-face];
    const Vec3 toward=face==0?normal:-normal;
    Vec3 p=incident.p-ref.p;
    Vec3 span[2]{};
    int freeCount=0;
    for (int i=0;i<3;++i) {
        float c=dot(toward,incident.axis[i]);
        if(std::abs(c)<=coplanar && freeCount<2)span[freeCount++]=incident.axis[i]*incident.extent[i];
        else p=p+incident.axis[i]*std::copysign(incident.extent[i],c);
    }
    Polygon poly;
    poly.append(p-span[0]-span[1]);
    if(freeCount)poly.append(p+span[0]-span[1]);
    if(freeCount==2) {
        poly.append(p+span[0]+span[1]);
        poly.append(p-span[0]+span[1]);
    }
    for(int i=0;i<3;++i)if(i!=ia) {
        poly.clip(ref.axis[i],ref.extent[i]);
        poly.clip(-ref.axis[i],ref.extent[i]);
    }
    const int count=std::min(capacity,poly.count);
    for(int i=0;i<count;++i)
        contacts[i]={origin+ta.rotate(ref.p+poly.v[i]+(face?normal*depth:Vec3{})),worldNormal,depth};
    return count;
}

// The query and the triangle tests must use the same local planes.
// A face shared by more than one node is only tested on the first visit.
template<class Support,class Visitor>
void PhysWorld::visitContacts(Vec3 centre,Vec3 radius,Support support,Visitor visit) const {
    const Vec3 lo=centre-radius,hi=centre+radius;
    auto outside=[&](const CollisionTri& t) {
        return t.min_x>hi.x || t.max_x<lo.x || t.min_z>hi.z || t.max_z<lo.z ||
               t.min_y>hi.y || t.max_y<lo.y;
    };
    std::vector<uint32_t> todo,seen;
    for(const auto& section:sections_) {
        if(!section.bsp || !section.overlaps(lo,hi))continue;
        seen.clear();
        todo.push_back(0);
        const auto local=centre-section.origin;
        while(!todo.empty()) {
            const auto idx=todo.back();
            todo.pop_back();
            const auto node=section.bsp->node(idx);
            const auto n=node.normal;
            const float distance=dot(n,local)-node.distance;
            // The broad-phase AABB is insufficient here. Splits can
            // reference the same triangle with different stored planes.
            // Test the actual support in the BSP plane direction, then
            // visit the positive side first, as in the original query.
            const float extent=support(n);
            if(distance<=extent && node.negative)todo.push_back(node.negative);
            if(distance>=-extent && node.positive)todo.push_back(node.positive);
            if(std::abs(distance)>extent)continue;
            for(uint32_t k=0;k<node.count;++k) {
                const auto id=section.faces[node.triangle(k)];
                if(id==UINT32_MAX || outside(tris_[id]) ||
                   std::find(seen.begin(),seen.end(),id)!=seen.end())continue;
                seen.push_back(id);
                visit(tris_[id],section.origin,n,node.distance);
            }
        }
    }
    // A mesh without a serialized tree (also useful for editor primitives)
    // can still be tested against its triangle planes in the spatial grid.
    const int x0=int(std::floor(lo.x/CELL_SIZE)),x1=int(std::floor(hi.x/CELL_SIZE));
    const int z0=int(std::floor(lo.z/CELL_SIZE)),z1=int(std::floor(hi.z/CELL_SIZE));
    for(int x=x0;x<=x1;++x)for(int z=z0;z<=z1;++z) {
        for(const auto* index:{&wall_grid_,&road_grid_}) {
            auto cluster=index->find(cellKey(x,z));
            if(cluster==index->end())continue;
            for(auto id:cluster->second) {
                const auto& t=tris_[id];
                const auto& section=sections_[t.mesh];
                if(section.bsp || outside(t))continue;
                visit(t,section.origin,t.normal,dot(t.normal,t.a));
            }
        }
    }
}

int PhysWorld::hullContacts(Vec3 centre,Vec3 right,Vec3 up,Vec3 forward,Vec3 half,
                            WallContact* contacts,int capacity,
                            std::vector<WallContact>* surface_hits) const {
    if (capacity<=0) return 0;
    const Box box{centre,{right,up,forward},{half.x,half.y,half.z}};
    Contacts result{contacts,capacity,surface_hits};
    const Vec3 radius{box.radius(basis[0]),box.radius(basis[1]),box.radius(basis[2])};
    const Vec3 shift=box.local(centre);
    visitContacts(centre,radius,[&](Vec3 n){return box.radius(n);},[&](const CollisionTri& t,Vec3 origin,Vec3 n,float d) {
        const auto offset=box.local(origin)-shift;
        BoxTriangle tri{box,{box.local(t.a)+offset,box.local(t.b)+offset,box.local(t.c)+offset}};
        const Vec3 normal=box.local(n);
        tri.find(result,normal,dot(normal,offset)+d);
    });
    return result.count;
}

namespace {
// A tyre is a sphere cut by the two sidewall planes. In wheel space the
// hub is at the origin and the spin axis is Z. Test triangle vertices,
// edge projections, the face, the axle and all three edge/axle pairs.
struct Tread {
    const Box& frame;
    float radius,width,shoulder;
    Vec3 v[3];
    float depth=1.e10f;
    Vec3 normal{},point{};

    Vec3 support(Vec3 n) const {
        if(std::abs(n.z)*radius<=width)return n*radius;
        const float span=std::sqrt(n.x*n.x+n.y*n.y);
        // Perform the multiply before the divide for both coordinates.
        const float side=std::copysign(width,n.z);
        if(span==0.f)return {0,0,side};
        return {shoulder*n.x/span,shoulder*n.y/span,side};
    }
    bool axis(Vec3 n) {
        float sq=dot(n,n);
        if(sq<1.e-12f)return true;
        n=n*(1.f/std::sqrt(sq));
        const auto tip=support(n);
        float extent=dot(tip,n);
        float a=dot(v[0],n),b=dot(v[1],n),c=dot(v[2],n);
        float plus=extent+std::max({a,b,c}),minus=extent-std::min({a,b,c});
        if(plus<=0.f || minus<=0.f)return false;
        const float d=std::min(plus,minus);
        if(d<depth) {
            depth=d;
            normal=plus<minus?n:-n;
            point=plus<minus?-tip:tip;
        }
        return true;
    }

    // The parking garage predates the finite-width tread query. Here a
    // vertex or an edge contributes its closest point. Within the triangle
    // the distance comes from the plane stored by the mesh exporter.
    bool sphere(Vec3 plane,float distance,WallContact& hit) {
        const Vec3 a=v[0],b=v[1],c=v[2];
        const Vec3 ab=b-a,ac=c-a,bc=c-b;
        const float u=-dot(a,ab),v0=-dot(a,ac);
        const float s=dot(b,ab),t=-dot(b,bc);
        const float w=dot(c,ac),z=dot(c,bc);
        float denom=1.f;
        Vec3 closest{};
        if(u<=0 && v0<=0)closest=a;
        else if(s<=0 && t<=0)closest=b;
        else if(w<=0 && z<=0)closest=c;
        else if(z>0 && t>0 && s*z+dot(c,ab)*t<=0) {
            closest=b*z+c*t;
            denom=z+t;
        } else if(w>0 && v0>0 && u*w-dot(c,ab)*v0<=0) {
            closest=a*w+c*v0;
            denom=w+v0;
        } else if(s>0 && u>0 && v0*s-dot(b,ac)*u<=0) {
            closest=a*s+b*u;
            denom=s+u;
        } else {
            closest=plane*distance;
            denom=dot(plane,plane);
        }
        const float len=length(closest);
        if(denom<=0 || len>radius*denom)return false;
        const float penetration=radius-len/denom;
        if(penetration<=hit.penetration)return false;
        const auto dir=len>0 ? closest*(-1.f/len) : unit(plane);
        normal=dir;
        hit={frame.p+frame.world(dir*(-radius)),frame.world(dir),penetration};
        return true;
    }

    bool test(Vec3 plane,WallContact& hit) {
        for(auto p:v)if(!axis(p))return false;
        Vec3 edges[3]{v[1]-v[0],v[2]-v[1],v[0]-v[2]};
        for(int k=0;k<3;++k) {
            auto d=edges[k];
            const float length2=dot(d,d);
            if(length2>0 && !axis(v[k]-d*(dot(v[k],d)/length2)))return false;
        }
        if(!axis(plane) || !axis(basis[2]))return false;
        for(auto e:edges)if(!axis(cross(cross(e,basis[2]),e)))return false;
        if(depth<=hit.penetration)return false;
        hit={frame.p+frame.world(point),frame.world(normal),depth};
        return true;
    }
};
} // namespace

bool PhysWorld::tireContact(Vec3 centre,Vec3 right,Vec3 up,Vec3 forward,float radius,
                            float halfWidth,WallContact& contact,float& friction,WallContact& side) const {
    const Box frame{centre,{-forward,up,right},{}};
    const auto shift=frame.local(centre);
    const GeomSphere sphere(radius);
    const GeomTrimSphere tread(radius,halfWidth);
    contact=side={};
    auto support=[&](Vec3 n) {
        if(tire_shape_==TireShape::Sphere)return sphere.supportDistance(n);
        return tread.supportDistance(frame.local(n),length(n));
    };
    visitContacts(centre,{radius,radius,radius},support,
        [&](const CollisionTri& t,Vec3 origin,Vec3 n,float d) {
            const auto offset=frame.local(origin)-shift;
            Tread tire{frame,radius,halfWidth,tread.shoulder,
                {frame.local(t.a)+offset,frame.local(t.b)+offset,frame.local(t.c)+offset}};
            const auto plane=frame.local(n);
            // The tread and the sidewall can touch different faces on
            // the same step. Both demos use the contact direction in
            // wheel space to select the tyre brush or a rigid contact.
            WallContact hit{};
            const bool intersects=tire_shape_==TireShape::Sphere ?
                tire.sphere(plane,dot(plane,offset)+d,hit) : tire.test(plane,hit);
            if(!intersects)return;
            if(std::abs(tire.normal.z)*radius>halfWidth) {
                if(hit.penetration>side.penetration)side=hit;
            } else if(hit.penetration>contact.penetration) {
                contact=hit;
                friction=t.friction;
            }
        });
    return contact.penetration>0;
}
} // namespace artyshock

