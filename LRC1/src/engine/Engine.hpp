#pragma once

#include "../core/PakLoader.hpp"
#include "../physics/PhysWorld.hpp"
#include "../car/Car.hpp"
#include "../ai/AICar.hpp"
#include "Entity.hpp"
#include "RenderD3D9.hpp"
#include "AudioDSound.hpp"
#include "InputDInput.hpp"
#include <array>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

namespace artyshock {

struct CitySectorSlot {
    std::string loc_id;
    Mat4 root_transform;
    bool root_is_identity = true;
    Vec3 bound_center{};
    Vec3 bound_half_extents{200.0f, 30.0f, 200.0f};
    bool has_bound = false;

    std::filesystem::path pak_paths[3]; // 0=H, 1=M, 2=L
    bool lod_loaded[3]{false, false, false};
    std::vector<WorldMeshInstance> lod_instances[3];
    // -1 is the base context without a scene. -2 means an empty slot.
    static constexpr int empty=-2;
    int active_lod=-1, resident=empty;
    int requested=-1, standby=empty;
    uint32_t level_bytes[3]{};
    bool contains(int detail) const { return active_lod==detail || resident==detail; }
    EntityMng::Handle location;
    std::string scene_keys[3];
};

struct TireSmokeParticle {
    Vec3 pos{};
    Vec3 vel{};
    float radius = 0.2f;
    float grow_rate = 0.9f;
    float age = 0.0f;
    float lifetime = 1.1f;
    float angle = 0.0f;
    float spin_rate = 0.5f;
    float base_alpha = 0.42f;
};

/// Tire smoke particle emitter reconstructed from Particle / ResParticle (TypeInfo @ 0x005ab70c).
class TireSmokeSystem : public Entity {
    friend class DriveArchive;
public:
    const char* getClassName() const override { return "Particle"; }

    void emitPuff(const Vec3& contact_pos, const Vec3& car_vel, float intensity);
    void update(float dt);
    void buildRenderSprites(std::vector<SmokeParticleSprite>& out_sprites) const;
    void clear() { particles_.clear(); }
    size_t activeCount() const { return particles_.size(); }

private:
    static constexpr size_t MAX_PARTICLES = 512;
    std::vector<TireSmokeParticle> particles_;
    uint32_t rng_ = 0x9E3779B9u;
};

/// Reconstructed engine controller shared by Frunze and MEGA.
class CEngine {
    friend class DriveArchive;
public:
    CEngine() = default;
    CEngine(const CEngine&) = delete;
    CEngine& operator=(const CEngine&) = delete;
    ~CEngine() { shutdown(); }
    bool initialize(void* hwnd, const std::filesystem::path& root_dir, bool load_full_city = true, bool mute = false);
    bool isMega() const { return mega_; }
    bool ready() const { return car_chassis_gpu_ && !car_corner_wheels_gpu_[0].empty() &&
        !car_corner_wheels_gpu_[1].empty() && !car_corner_wheels_gpu_[2].empty() &&
        !car_corner_wheels_gpu_[3].empty() && !sectors_.empty() && total_world_tris_ > 0; }
    bool savePosition(const std::filesystem::path& path) const;
    bool loadPosition(const std::filesystem::path& path);
    bool importPosition(const std::filesystem::path& path);
    void resetPlayer(bool road = false);
    void tick(float dt, bool window_focused = true);
    void shutdown();

    EntityMng& entities() { return entities_; }
    const SceneMgr& scenes() const { return scenes_; }
    RenderD3D9& render() { return render_; }
    AudioDSound& audio() { return audio_; }
    InputDInput& input() { return input_; }
    PhysWorld& physics() { return *phys_world_; }
    Car& playerCar() { return *player_car_; }
    const AITrafficManager& traffic() const { return traffic_mgr_; }
    const TireSmokeSystem& smoke() const { return smoke_sys_; }
    void enableTireSmoke(bool enable) { extra_smoke_=enable; if(!enable)smoke_sys_.clear(); }

    const std::vector<Ptr<ResPack>>& loadedPacks() const { return packs_; }
    size_t decodedGeoCount() const { return decoded_geo_count_; }
    size_t totalWorldTriangles() const { return total_world_tris_; }
    size_t instancedWorldNodes() const { return total_instanced_nodes_; }
    size_t sectorCount() const { return sectors_.size(); }
    const std::vector<CitySectorSlot>& sectors() const { return sectors_; }
    void activeLodCounts(int& out_h, int& out_m, int& out_l) const;

    double elapsedTime() const { return elapsed_sec_; }
    uint64_t frameCount() const { return frame_count_; }

private:
    Ptr<ResPack> loadPakResources(const std::filesystem::path& pak_path,
                                  std::unordered_map<std::string, GeoMeshData>& out_geos);
    void processGlobalContext(const ResPack& pack,
                              const std::unordered_map<std::string, GeoMeshData>& geos);
    void processLevelContext(const ResPack& pack,
                             const std::unordered_map<std::string, GeoMeshData>& geos);
    bool ensureSectorLodLoaded(CitySectorSlot& sec, int lod_idx, PhysWorld* collision);
    void setSectorDetail(CitySectorSlot& sector,int next);
    void rebuildWorldInstances();
    void updateSectorLODs(const Vec3& cam_pos,float interval,bool initial=false);
    void emitWheelSkidAndSmoke(float dt);
    void drawPlayer();
    void meterOpening(bool placed);

    bool mega_ = false, have_start_ = false;
    Vec3 level_start_{};
    Vec3 opening_eye_{};
    float fov_x_ = 1.2f, camera_distance_ = 5.f;
    float start_yaw_ = 0.72f;
    std::filesystem::path root_dir_;
    std::filesystem::path sm2_dir_;
    RenderD3D9 render_;
    AudioDSound audio_;
    InputDInput input_;
    EntityMng entities_;
    SceneMgr scenes_;
    Ptr<Level> level_;
    Ptr<WheelTrace> trace_;
    Ptr<PhysWorld> phys_world_;
    Ptr<Car> player_car_;
    AITrafficManager traffic_mgr_;
    TireSmokeSystem smoke_sys_;

    Ptr<GpuMesh> car_chassis_gpu_;
    struct WheelPart {
        Ptr<GpuMesh> mesh;
        Mat4 local;
        bool spins=true;
        Mat4 transform(const Car& car,int corner) const {
            return multiplyMat4(local,spins?car.wheelWorldMatrix(corner):car.wheelBaseWorldMatrix(corner));
        }
    };
    std::array<std::vector<WheelPart>, 4> car_corner_wheels_gpu_;

    std::vector<CitySectorSlot> sectors_;
    std::vector<size_t> visible_sectors_;
    // The game reads a single context at a time. Decoded resources
    // are resident here so disk performance cannot change a replay.
    struct Transfer {
        size_t sector=0;
        int detail=CitySectorSlot::empty;
        double bytes=0;
        unsigned staging=2;
    } transfer_;

    bool extra_smoke_ = false;
    float smoke_emit_accum_ = 0.0f;
    std::vector<TrafficLightLampVisual> lamp_visuals_;
    std::vector<SmokeParticleSprite> smoke_sprites_;

    std::vector<Ptr<ResPack>> packs_;
    size_t decoded_geo_count_ = 0;
    size_t total_world_tris_ = 0;
    size_t total_instanced_nodes_ = 0;
    double elapsed_sec_ = 0.0;
    uint64_t frame_count_ = 0;
};

} // namespace artyshock
