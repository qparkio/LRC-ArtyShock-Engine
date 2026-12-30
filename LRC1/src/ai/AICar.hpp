#pragma once

#include "../car/Car.hpp"
#include "../engine/RenderD3D9.hpp"
#include "../engine/SceneGraph.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <random>
#include <unordered_map>
#include <vector>

namespace artyshock {

class AILane : public Entity {
public:
    const char* getClassName() const override { return "AILane"; }
    std::string road_name;
    Vec3 road_center{};
    float road_radius=0;
    float speed_limit_ms = 16.0f;
    float total_length_m = 0.0f;
    bool is_race_trace = false;
    int stop_light_group = -1; // -1 = none, 0 = Phase A (N-S), 1 = Phase B (E-W)
    uint32_t stop_isect_idx = 0;

    std::vector<Vec3> ctrl_pts;
    std::vector<Vec3> sampled_pts;
    std::vector<float> cumulative_len;
    std::vector<uint32_t> next_lane_ids;

    unsigned strip = 0, strips_per_direction = 1;
    float speedFactor() const;
    void buildArcLengthTable(const AILane* before=nullptr, const AILane* after=nullptr);
    void evalAtDistance(float dist_m, Vec3& out_pos, float& out_yaw, float& out_curvature, Vec3* direction=nullptr) const;

private:
    // An open uniform spline with degree N-1 has a single Bezier span.
    std::vector<Vec3> spline_;
    float span_length_ = 0;
    float lengthTo(float t) const;
};

class AIFlatLane : public AILane {
public:
    const char* getClassName() const override { return "AIFlatLane"; }
};

class AIBezierLane : public AILane {
public:
    const char* getClassName() const override { return "AIBezierLane"; }
};

class AIBSplineLane : public AILane {
public:
    const char* getClassName() const override { return "AIBSplineLane"; }
};

class AIRoad : public Entity {
public:
    const char* getClassName() const override { return "AIRoad"; }
    float speed_limit_ms = 11.f;
    Vec3 center{};
    float radius=0;
    std::string previous,next;
    std::vector<uint32_t> lane_ids;
};

class AIIntersection : public AIRoad {
public:
    const char* getClassName() const override { return "AIIntersection"; }
};

/// Road network decoded from roads.rff / trace1.rff (TypeInfo @ 0x005aa050).
class AIRout : public Entity {
public:
    const char* getClassName() const override { return "AIRout"; }
    std::vector<Ptr<AIBSplineLane>> lanes;
    std::vector<Ptr<AIRoad>> roads;
    std::vector<Ptr<AIIntersection>> intersections;

    bool loadFromRffBytes(const std::vector<uint8_t>& rff_bytes, bool mark_as_race_trace = false);
    void buildTopologyLinks();
};

class AIBubble : public Entity {
public:
    const char* getClassName() const override { return "AIBubble"; }
    float radius = 80.f;
    float density = .03f;
    float min_spawn_radius = 40.0f;
    float max_spawn_radius = 280.0f;
    float despawn_radius   = 350.0f;
};

struct TrafficSignalPost {
    Vec3 base_pos{};
    int phase_group = 0; // 0 = Phase A, 1 = Phase B
    uint32_t isect_idx = 0;
};

/// Working 3D intersection traffic-light controller (TypeInfo @ 0x005aa0b0).
class AITrafficLightSet : public Entity {
public:
    const char* getClassName() const override { return "AITrafficLightSet"; }

    enum class SignalState { Green = 0, GreenBlink = 1, Yellow = 2, Red = 3, RedYellow = 4 };

    float cycle_time = 0.0f;
    static constexpr float CYCLE_PERIOD = 32.0f;
    std::vector<TrafficSignalPost> posts;

    SignalState stateForGroup(int group, uint32_t isect_idx) const;
    bool shouldStop(int group, uint32_t isect_idx) const;
};

class AITrafficControl : public Entity {
public:
    const char* getClassName() const override { return "AITrafficControl"; }
};

class AIAccidentControl : public Entity {
public:
    const char* getClassName() const override { return "AIAccidentControl"; }
};

class AICar : public Entity {
public:
    const char* getClassName() const override { return "AICar"; }
    float target_speed_ms = 15.0f;
};

struct TrafficWheelPart {
    Ptr<GpuMesh> mesh;
    Mat4 local_mat;
};

struct TrafficArchetype {
    std::string id;
    Ptr<GpuMesh> body_mesh;
    Mat4 body_local_mat;
    std::array<Vec3, 4> wheel_mounts{{
        {-0.74f, 0.32f,  1.45f},
        { 0.74f, 0.32f,  1.45f},
        {-0.74f, 0.32f, -1.32f},
        { 0.74f, 0.32f, -1.32f}
    }};
    std::array<std::vector<TrafficWheelPart>, 4> wheel_parts;
    float wheel_radius = 0.32f;
    float ground_offset = 0.f;
    float half_width = 0.88f;
    float half_length = 2.15f;
    float half_height = .7f;
    Vec3 center{};
    float wheelbase = 2.5f;
    float min_speed_delta=-3.f, max_speed_delta=.5f;
    float min_accel=5.f, max_accel=8.f, min_brake=-8.f, max_brake=-5.f;
    float min_gap=.3f, max_gap=1.f;
    float decision_min=5.f, decision_max=10.f;
};

/// Decoded 90-byte preset from TOpponent in ctxGlob_states.bin (Geo_brabus / Geo_nexia).
struct OpponentPreset {
    std::string geo_entity_name; // e.g. "Geo_brabus", "Geo_nexia"
    float steer_gain = 0.20f;
    float steer_damp = 0.08f;
    float corner_lat_g = 0.75f;
    float accel_cruise = 10.0f;
    float accel_max = 15.0f;
    float brake_max = 15.0f;
    float catchup_aggression = 0.5f;
    float overtake_offset_m = 2.0f;
};

class AIAmbientCar : public Entity {
public:
    const char* getClassName() const override { return "AIAmbientCar"; }
    uint32_t archetype_idx = 0;
    uint32_t lane_idx = 0;
    float lane_dist_m = 0.0f;
    float lateral_offset_m = 0.0f;
    float accel = 5.f, decel = -8.f, headway = .3f;
    float current_speed_ms = 12.0f;
    float desired_speed_ms = 14.0f;

    Vec3 position{};
    Vec3 velocity{};
    float yaw = 0.0f;
    float pitch = 0.0f;
    float roll = 0.0f;
    float steer_angle = 0.0f;
    float wheel_spin = 0.0f;
    float ground_offset = 0.f;
    bool active = false;
    bool near_camera=false, dynamic=false;
    Vec3 segment_start{},segment_end{};
    Vec3 initial_velocity{},target_velocity{};
    float start_speed=0, acceleration=0;
    float cruise=0, decision_time=0, elapsed=0;
    float start_yaw=0,end_yaw=0;
    Quat start_rotation{},end_rotation{},rotation{};
    dynamics::Body rigid{};
    int island_id=-1;
    Mat4 driver_pose;
    Mat4 simulationPose() const;

    Mat4 rootWorldMatrix() const;
    Mat4 chassisWorldMatrix(const TrafficArchetype& arch) const;
    Mat4 wheelWorldMatrix(const TrafficArchetype& arch, int wheel_index, const Mat4& part_local) const;
};

/// Street-racing rival entity reconstructed from TOpponent / AIOpponentCar (TypeInfo @ 0x005a9ff0).
class AIOpponentCar : public AIAmbientCar {
public:
    const char* getClassName() const override { return "AIOpponentCar"; }
    OpponentPreset preset;
    float target_lateral_offset_m = 0.0f;
    float total_race_dist_m = 0.0f;
    bool is_drifting = false;
};

/// Live AI traffic + intersection traffic lights + TOpponent street race manager.
class AITrafficManager {
    friend class DriveArchive;
public:
    bool addRffNetwork(const std::vector<uint8_t>& rff_bytes, bool is_race_trace = false);
    bool loadOpponentPresets(const std::vector<uint8_t>& states_bin, const EntityStateSlice& slice);
    bool loadTrafficSettings(const std::vector<uint8_t>& states, const EntityStateSlice& slice);
    void registerArchetype(TrafficArchetype arch);

    void spawnInitialTraffic(const Vec3& player_pos, float player_yaw,
                             const PhysWorld* world, size_t max_cars = 1024);
    bool duel = false;
    void resetOpponentNearPlayer(const Vec3& player_pos, float player_yaw, const PhysWorld* world);

    void update(float dt, Car* player_car, const PhysWorld* world);
    int addContacts(dynamics::Island& island,dynamics::Body* bodies,Car& player,
                    const PhysWorld& world,float h,float fraction,const PhysicsEvents& notify);
    void finishStep(const dynamics::Body* bodies,float fraction);
    void render(RenderD3D9& renderer) const;
    void gatherTrafficLightVisuals(const Vec3& cam_pos, std::vector<TrafficLightLampVisual>& out_lamps) const;
    void clear();

    bool findPlayerSpawnOnRoad(const PhysWorld* world, Vec3& out_pos, float& out_yaw) const;

    const AIOpponentCar* opponent() const { return opponent_car_.get(); }
    int playerRacePosition() const { return player_race_pos_; }
    float opponentGapMeters() const { return opponent_gap_m_; }

    size_t laneCount() const { return network_.lanes.size(); }
    size_t intersectionCount() const { return network_.intersections.size(); }
    size_t trafficLightPostCount() const { return traffic_lights_.posts.size(); }
    size_t opponentPresetCount() const { return opponent_presets_.size(); }
    size_t archetypeCount() const { return archetypes_.size(); }
    size_t activeCarCount() const;
    const AIAmbientCar& ambient(size_t i) const { return *cars_.at(i); }
    const TrafficArchetype& model(size_t i) const { return archetypes_.at(i); }

private:
    void buildTrafficLightPosts(const PhysWorld* world);
    void updateOpponent(float dt, Car* player_car, const PhysWorld* world);

    AIRout network_;
    AIBubble bubble_;
    AITrafficLightSet traffic_lights_;
    std::vector<TrafficArchetype> archetypes_;
    std::vector<OpponentPreset> opponent_presets_;
    std::vector<Ptr<AIAmbientCar>> cars_;
    std::vector<size_t> driver_order_;
    std::vector<uint8_t> loaded_lanes_;
    Ptr<AIAmbientCar> placeDriver(uint32_t model, const std::vector<uint32_t>& lanes,
                                  float height, const PhysWorld* world);
    void streamRoads(const Car& player, const PhysWorld* world);
    Ptr<AIOpponentCar> opponent_car_;

    float player_race_dist_m_ = 0.0f;
    struct RaceSection {
        uint32_t lane;
        float start;
    };
    std::vector<RaceSection> race_route_;
    float race_length_m_ = 0.0f;
    float race_start_m_ = 0.0f;
    double opponent_section_start_m_ = 0.0;
    void updatePlayerProgress(const Vec3& pos);
    int player_race_pos_ = 1;
    float opponent_gap_m_ = 0.0f;

    struct Entry { std::string name; float weight; };
    std::vector<Entry> population_;
    size_t population_limit_=15;
    uint32_t seed_ = 1234;
    std::mt19937 traffic_rng_;
    uint32_t samples_=0;
    float sampleUnit();
    uint32_t sampleModel();
    void configureDriver(AIAmbientCar& car);
    float cruiseSpeed(const TrafficArchetype& model, const AILane& lane);
};

} // namespace artyshock
