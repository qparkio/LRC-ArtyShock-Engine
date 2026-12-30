#pragma once

#include "../engine/Entity.hpp"
#include "Shapes.hpp"
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace artyshock {

class Material : public Entity {
public:
    const char* getClassName() const override { return "Material"; }
    float friction = 1.0f;
    float restitution = 0.1f;
    float rolling_resistance = 0.015f;
    float slip_threshold=.3f,body_friction=.2f,body_bounce=.2f;
    std::string tyre_sound,body_sound;
    bool load(const std::vector<uint8_t>& bytes,size_t start,size_t end);
};

class MaterialDB : public Entity {
public:
    const char* getClassName() const override { return "MaterialDB"; }
    std::unordered_map<std::string, Ptr<Material>> materials;
    bool load(const std::vector<uint8_t>& bytes,const EntityStateSlice& list,
              const EntityStateSlice& data,const EntityTemplateHeader& definitions);
};

struct CollisionTri {
    Vec3 a, b, c;
    Vec3 normal;
    float min_x, max_x, min_y, max_y, min_z, max_z;
    float friction = 1.0f;
    bool is_wall = false;
    // a/b/c are relative to the mesh translation. AABBs are world-space.
    uint32_t mesh = 0;
};

struct GroundHit {
    float y = 0.0f;
    Vec3 normal{0.0f, 1.0f, 0.0f};
    float friction = 1.0f;
};

struct WallContact {
    Vec3 point{};
    Vec3 normal{};
    float penetration = 0.0f;
};

// One presentation or one fixed substep. Keep both time endpoints,
// since subtracting and adding a float need not recover the same value.
struct PhysicsEvents {
    EntityMng* listeners=nullptr;
    const Entity* source=nullptr;
    float start=0, end=0, interval=0;
    template<class T> void send(bool after=false) const {
        if(!listeners)return;
        T event;
        event.sender=source;
        event.time=after?end:start;
        event.end_time=end;
        event.step=interval;
        listeners->broadcast(event);
    }
    void contact(int a,int b,const WallContact& hit,float speed) const {
        if(!listeners)return;
        EventPhysCollideContact event;
        event.sender=source;
        event.time=start;
        event.end_time=end;
        event.step=interval;
        event.point=hit.point;
        event.normal=hit.normal;
        event.penetration=hit.penetration;
        event.relative_speed=speed;
        event.body=a;
        event.other=b;
        listeners->broadcast(event);
    }
};

namespace dynamics { struct Body; }

// Point and normal are expressed in world space, normal towards A.
int vehicleContacts(const dynamics::Body& a,Vec3 offsetA,Vec3 halfA,
                    const dynamics::Body& b,Vec3 offsetB,Vec3 halfB,
                    WallContact* contacts,int capacity);

/// 3D Physics world reconstructed from PhysWorld (0x00445380, step=0.005s in ctxGlob_states.bin)
/// & ODE 0.5 / ArtyShock collide.cpp (0x00500000) spatial triangle grid for both road elevation
/// and 3D building/guardrail/curb collisions.
class PhysWorld : public Entity {
    friend class DriveArchive;
public:
    const char* getClassName() const override { return "PhysWorld"; }

    void setGravity(const Vec3& g) { gravity_ = g; }
    const Vec3& gravity() const { return gravity_; }
    void setRoadMaterial(const Ptr<Material>& material) { road_material_=material; }
    const Material* roadMaterial() const { return road_material_.get(); }
    void setFixedStep(float h) { if (h > 1e-4f && h < 0.05f) fixed_step_ = h; }
    float fixedStep() const { return fixed_step_; }
    void step(float dt);

    void clearStaticGeometry();
    enum class TireShape { Tread, Sphere };
    void setTireShape(TireShape shape) { tire_shape_=shape; }
    size_t collisionTreeCount() const { return tree_count_; }

    // Frunze first streams the distant sectors, then replaces them with
    // the nearby collision meshes. Keep both sets resident so that disk
    // speed and the render frame rate cannot change the car simulation.
    void setOpeningGeometry(std::unique_ptr<PhysWorld> layer, float duration) {
        opening_=std::move(layer);
        opening_duration_=duration;
    }
    const PhysWorld* geometryAt(float age) const {
        return opening_ && age<opening_duration_ ? opening_.get() : this;
    }

    /// Indexes both drivable road/ramp triangles and vertical wall/barrier triangles.
    void addStaticWorldMesh(const GeoMeshData& mesh, const Mat4* world_transform = nullptr);

    /// Cast a downward ray from ref_y. Higher decks and ceilings are excluded.
    bool sampleGround(float x, float z, float ref_y, GroundHit& out_hit) const;
    bool sampleGroundHeight(float x, float z, float ref_y, float& out_y) const;

    /// Collides a 3D bounding sphere against vertical walls/barriers/buildings.
    /// Returns true with deepest contact normal & penetration if intersecting.
    bool collideSphereWalls(const Vec3& center, float radius, WallContact& out_contact) const;

    /// Contacts of an oriented vehicle hull with static level triangles.
    int hullContacts(Vec3 centre,Vec3 right,Vec3 up,Vec3 forward,Vec3 half,
                     WallContact* contacts,int capacity,
                     std::vector<WallContact>* surface_hits=nullptr) const;

    /// Rounded tread and flat sidewalls against the static triangle mesh.
    bool tireContact(Vec3 centre,Vec3 right,Vec3 up,Vec3 forward,float radius,
                     float halfWidth,WallContact& contact,float& friction,WallContact& side) const;

    /// Finds a flat drivable asphalt spawn point on the loaded road network.
    Vec3 findSpawnPoint() const;
    void setPreferredSpawn(const Vec3& pos) { default_spawn_ = pos; has_spawn_ = true; }

    double simTime() const { return sim_time_; }
    size_t triangleCount() const { return tris_.size(); }
    size_t roadTriangleCount() const { return road_tri_count_; }
    size_t wallTriangleCount() const { return wall_tri_count_; }

private:
    static int64_t cellKey(int cx, int cz) {
        return static_cast<int64_t>(cx) * 4294967296LL + static_cast<uint32_t>(cz);
    }

    static constexpr float CELL_SIZE = 4.0f;
    Vec3 gravity_{0.0f, -9.81f, 0.0f};
    Ptr<Material> road_material_;
    double sim_time_ = 0.0;
    double accumulator_ = 0.0;
    float fixed_step_ = 0.005f; // 200 Hz from ctxGlob_states.bin (0x3ba3d70a)

    using Section=GeomBSP;
    template<class Support,class Visitor>
    void visitContacts(Vec3 centre,Vec3 radius,Support support,Visitor visit) const;
    std::vector<Section> sections_{1};
    size_t tree_count_=0;
    std::unique_ptr<PhysWorld> opening_;
    float opening_duration_=0;
    TireShape tire_shape_=TireShape::Tread;
    std::vector<CollisionTri> tris_;
    CollisionTri worldTriangle(const CollisionTri& t) const;
    size_t road_tri_count_ = 0;
    size_t wall_tri_count_ = 0;
    std::unordered_map<int64_t, std::vector<uint32_t>> road_grid_;
    std::unordered_map<int64_t, std::vector<uint32_t>> wall_grid_;
    Vec3 default_spawn_{540.0f, 13.0f, 1140.0f};
    bool has_spawn_ = false;
};

} // namespace artyshock
