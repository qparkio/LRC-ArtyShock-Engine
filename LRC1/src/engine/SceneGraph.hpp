#pragma once

#include "Entity.hpp"
#include "../core/PakLoader.hpp"
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace artyshock {

/// Unified 80-byte vertex matching all ArtyShock SM 2.0 vertex declarations
/// across generalMtl_0..34.shbin, water_7..10.shbin, and skyBox_0..3.shbin:
/// - POSITION0 (FLOAT3), NORMAL0 (FLOAT3), COLOR0 (FLOAT4 linear HDR _vrtdiff GI),
/// - TANGENT0 (FLOAT4 TBN tangent), TEXCOORD0..2 (FLOAT2 x 3).
struct GeoVertex {
    float x = 0.0f, y = 0.0f, z = 0.0f;
    float nx = 0.0f, ny = 1.0f, nz = 0.0f;
    float cr = 165.0f, cg = 175.0f, cb = 205.0f, ca = 1.0f;
    float tx = 1.0f, ty = 0.0f, tz = 0.0f, tw = 1.0f;
    float u0 = 0.0f, v0 = 0.0f;
    float u1 = 0.0f, v1 = 0.0f;
    float u2 = 0.0f, v2 = 0.0f;
};

class BodyDamage;
struct GeoSubmeshBatch {
    Vec3 sphere_center{};
    float sphere_radius=0;
    int damage_slot=-1,damage_mesh=0;
    std::string part, variant; // Named slots, e.g. Stock_BumperF / Dmg_2.
    std::string texture_name;   // Role 1: diffuse (tBase) or waves1 bump (tBump)
    std::string detail_name;    // Role 2: dirt/detail map (tAdd)
    std::string lightmap_name;  // Role 3: HDR lightmap stem (tLightmap_rgb + tLightmap_l16)
    std::string envmap_name;    // Role 7/8: reflection/sky cubemap (tEnvMap_rgb + tEnvMap_l16)
    uint32_t index_start = 0;
    uint32_t source_triangle = 0;
    uint32_t tri_count = 0;
    uint8_t lightmap_uv_set = 2, detail_uv_set = 1;
    Vec3 diffuse_color{1,1,1};
    float bump_scale=1.f;
    float diffuse = 1.f;
    float specular = 0.f;
    float reflectivity = 0.0f;
    Vec3 spec_color{};
    Vec3 emit_color{};
    bool cull_back_faces=true;
    bool alpha_opacity=false;
    bool alpha_gloss = false;
    bool reflect = false;
    float opacity = 1.0f;
    float emission = 0.0f;
    bool alpha_blend = false;
    bool alpha_mask = false;
    bool is_skybox = false;
    bool is_water = false;
};

// Serialized binary space partition from the end of a 21.2 mesh.
// Node offsets count 20-byte units. Polygon indices are packed in 24 bits.
class GeoBsp {
public:
    struct Node {
        Vec3 normal;
        float distance;
        uint32_t negative, positive, count;
        const uint8_t* faces;
        uint32_t triangle(uint32_t i) const {
            auto p=faces+i*3;
            return p[0] | (uint32_t(p[1])<<8) | (uint32_t(p[2])<<16);
        }
    };
    static std::shared_ptr<const GeoBsp> read(const uint8_t* p, size_t size, uint32_t triangles);
    Node node(uint32_t index) const;
    uint32_t triangleCount() const { return triangles_; }
private:
    uint32_t triangles_=0;
    std::vector<uint8_t> data_;
};

struct GeoMeshData {
    std::string name;
    Vec3 bbox_center{};
    Vec3 bbox_extents{};
    float bbox_radius = 0.0f;
    std::vector<GeoVertex> vertices;
    std::vector<uint32_t> indices;
    std::vector<GeoSubmeshBatch> batches;
    std::shared_ptr<const GeoBsp> bsp;

    /// Decodes an ArtyShock "21.2" .geo binary payload (reconstructed from 0x00504260)
    /// and computes per-vertex tangents for SM 2.0 bump/water shaders.
    static bool parse212(const std::string& mesh_name,
                         const uint8_t* data, size_t len,
                         GeoMeshData& out);

    // Bind the stock garage variants to their local impact spheres.
    void selectGarageBody(BodyDamage& damage,Vec3 offset);
    bool exportWavefrontOBJ(const std::filesystem::path& obj_path) const;
};

/// Entry inside *_entity.bin mapping an entity name to its state slices in *_states.bin.
struct EntityStateSlice {
    std::string name;
    std::vector<std::pair<uint32_t, uint32_t>> state_offsets;
    uint32_t end_offset = 0;
};

/// Recursive scene-graph node decoded from *_states.bin (Transform, Mesh, Light, Camera).
struct StateSceneNode {
    std::string class_name;
    std::string name;
    std::string tag1;
    std::string tag2,tag3;
    Mat4 local_matrix;
    uint32_t flags = 0;

    std::string mesh_scene_path;
    std::string mesh_vrtdiff_key;
    uint32_t mesh_flags = 0;

    Vec3 light_rgb{};
    uint32_t light_type = 0;
    float light_intensity = 0;
    Vec3 light_attenuation{0,0,1};
    float inner_cone=0, outer_cone=0;

    float cam_fov_x = 0.95f;
    float cam_fov_y = 0.66f;
    float cam_near = 0.03f;
    float cam_far = 6000.0f;

    std::vector<StateSceneNode> children;
};

bool parseEntityBinSlices(const std::vector<uint8_t>& entity_bin,
                          std::vector<EntityStateSlice>& out_slices);

bool parseStateSceneTree(const std::vector<uint8_t>& states_bin,
                         const EntityStateSlice& slice,
                         StateSceneNode& out_root);

Mat4 multiplyMat4(const Mat4& a, const Mat4& b);

class TransformNode : public Entity {
public:
    const char* getClassName() const override { return "Transform"; }
    Mat4 local_matrix;
    Mat4 world_matrix;
    std::vector<Ptr<TransformNode>> children;
    std::string tag1,tag2,tag3;
    uint32_t flags=0;
    Vec3 worldPosition() const { return {world_matrix.m[12],world_matrix.m[13],world_matrix.m[14]}; }
    void updateWorld(const Mat4& parent) {
        world_matrix=multiplyMat4(local_matrix,parent);
        for(auto& child:children)child->updateWorld(world_matrix);
    }
};

class CameraNode : public TransformNode {
public:
    const char* getClassName() const override { return "Camera"; }
    float fov_deg = 60.0f, fov_x=.95f, fov_y=.66f;
    float near_plane = 0.25f;
    float far_plane = 2500.0f;
};

class MeshNode : public TransformNode {
public:
    const char* getClassName() const override { return "Mesh"; }
    std::string scene_path;
    std::string submesh_name, vertex_light_key;
    uint32_t mesh_flags=0;
};

class LightNode : public TransformNode {
public:
    const char* getClassName() const override { return "Light"; }
    Vec3 color{1.0f, 1.0f, 1.0f};
    float range = 50.0f;
    float intensity=0.f;
    uint32_t type=0;
    Vec3 attenuation{0,0,1};
    Vec3 radiance() const {
        const float k=683.f*40.f*intensity;
        return {k*color.x,k*color.y,k*color.z};
    }
};

class LightPointNode : public LightNode {
public:
    const char* getClassName() const override { return "LightPoint"; }
    float falloff(float distance) const {
        const auto a=attenuation;
        return 1.f/std::max(.01f,a.x+a.y*distance+a.z*distance*distance);
    }
};
class LightSpotNode final : public LightPointNode {
public:
    const char* getClassName() const override { return "LightSpot"; }
    float inner_cone=0,outer_cone=0;
    float coneFactor(float angle) const {
        if(angle<=inner_cone)return 1;
        if(angle>=outer_cone)return 0;
        return (outer_cone-angle)/(outer_cone-inner_cone);
    }
};
class LightDirNode final : public LightNode {
public:
    const char* getClassName() const override { return "LightDir"; }
    Vec3 direction() const { return {world_matrix.m[0],world_matrix.m[1],world_matrix.m[2]}; }
};
class LocatorNode final : public TransformNode {
public:
    const char* getClassName() const override { return "Locator"; }
    float heading() const { return std::atan2(world_matrix.m[8],world_matrix.m[10]); }
};
class SoundNode final : public TransformNode {
public:
    const char* getClassName() const override { return "Sound"; }
    std::string bank;
    float volume=1;
    void play(class AudioDSound& audio) const;
};
class SceneMgr : public Entity {
public:
    const char* getClassName() const override { return "SceneMgr"; }
    std::vector<Ptr<TransformNode>> nodes;
    Ptr<TransformNode> initialize(const StateSceneNode& node,const Mat4& parent={});
    void terminate() { nodes.clear(); }
};

struct ResGeo final : RefCounted {
    GeoMeshData mesh;
    bool load(const LoadedResource& r) {
        return r.type==ResourceType::ResGeo && !r.payload.empty() &&
            GeoMeshData::parse212(r.name,r.payload.data(),r.payload.size(),mesh);
    }
};

class GeomScene : public Entity {
public:
    const char* getClassName() const override { return "GeomScene"; }
    GeoMeshData mesh;
    bool initialize(const LoadedResource& r) {
        ResGeo geo;
        if(!geo.load(r))return false;
        mesh=std::move(geo.mesh);
        return true;
    }
    void terminate() { mesh={}; }
};

} // namespace artyshock
