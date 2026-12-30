#include "Engine.hpp"

#include <windows.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string_view>
#include <type_traits>

namespace artyshock {
namespace {
using Bytes=std::vector<uint8_t>;
constexpr std::string_view magic="LRC1_DRIVE_V2";
constexpr std::size_t maxBytes=2u*1024*1024;
struct InvalidSave {};
void check(bool valid) { if(!valid)throw InvalidSave{}; }

Bytes readFile(const std::filesystem::path& path) {
    std::ifstream in(path,std::ios::binary|std::ios::ate);
    const auto len=in.tellg();
    check(len>0 && len<=std::streamoff(maxBytes));
    Bytes bytes(static_cast<size_t>(len));
    in.seekg(0);
    check(bool(in.read(reinterpret_cast<char*>(bytes.data()),len)));
    return bytes;
}

// Write in the destination directory. A short write or a full disk must
// leave the last successful F5 file intact.
bool replaceFile(const std::filesystem::path& path,const Bytes& bytes) {
    auto tmp=path;
    tmp+=L"."+std::to_wstring(GetCurrentProcessId())+L".tmp";
    HANDLE f=CreateFileW(tmp.c_str(),GENERIC_WRITE,0,nullptr,CREATE_NEW,FILE_ATTRIBUTE_NORMAL,nullptr);
    if(f==INVALID_HANDLE_VALUE)return false;
    DWORD wrote=0;
    bool ok=WriteFile(f,bytes.data(),DWORD(bytes.size()),&wrote,nullptr) &&
            wrote==bytes.size() && FlushFileBuffers(f);
    if(!CloseHandle(f))ok=false;
    if(ok && MoveFileExW(tmp.c_str(),path.c_str(),MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH))
        return true;
    DeleteFileW(tmp.c_str());
    return false;
}

uint32_t checksum(const Bytes& data,size_t n) {
    uint32_t sum=2166136261u;
    for(size_t i=0;i<n;++i)sum=(sum^data[i])*16777619u;
    return sum;
}

bool inMap(Vec3 p) {
    return std::abs(p.x)<10000 && std::abs(p.z)<10000 && std::abs(p.y)<2000;
}
} // namespace

// Only numeric fields cross the file boundary. Resource objects, COM
// interfaces, entity handles and intrusive reference counts stay in memory.
// All supported Windows targets are little-endian. Store collection counts
// and indices in 32 bits, including in an x64 build.
class DriveArchive {
    const CEngine& spec;
    Bytes data;
    size_t cursor=0;
    bool reading=false;

    template<class T> void number(T& value) {
        using V=std::remove_const_t<T>;
        static_assert(std::is_arithmetic_v<V> && !std::is_same_v<V,bool>);
        if(reading) {
            check(cursor<=data.size() && sizeof(V)<=data.size()-cursor);
            if constexpr (!std::is_const_v<T>)std::memcpy(&value,data.data()+cursor,sizeof(V));
            else throw InvalidSave{};
            cursor+=sizeof(V);
        } else {
            const auto* p=reinterpret_cast<const uint8_t*>(&value);
            data.insert(data.end(),p,p+sizeof(V));
        }
        if constexpr(std::is_floating_point_v<V>)
            check(std::isfinite(value) && std::abs(value)<1.e12);
    }
    template<class T> void field(T& v) {
        using V=std::remove_const_t<T>;
        if constexpr(std::is_same_v<V,Vec3>) fields(v.x,v.y,v.z);
        else if constexpr(std::is_same_v<V,Quat>) {
            fields(v.x,v.y,v.z,v.w);
            const float norm=v.x*v.x+v.y*v.y+v.z*v.z+v.w*v.w;
            check(norm>.8f && norm<1.2f);
        } else if constexpr(std::is_same_v<V,bool>) {
            uint8_t byte=v?1:0;
            number(byte);
            check(byte<=1);
            if constexpr(!std::is_const_v<T>)if(reading)v=(byte!=0);
        } else number(v);
    }
    template<class... T> void fields(T&... v) { (field(v),...); }

    template<class T> void index(T& i,size_t limit) {
        uint32_t n=uint32_t(i);
        number(n);
        check(n<limit);
        if constexpr(!std::is_const_v<T>)if(reading)i=n;
    }
    template<class C> void count(C& container,size_t limit) {
        uint32_t n=uint32_t(container.size());
        number(n);
        check(n<=limit);
        if constexpr(!std::is_const_v<C>)if(reading)container.resize(n);
    }
    void expected(size_t size) {
        uint32_t n=uint32_t(size);
        number(n);
        check(n==size);
    }

    void controls(CarControlState& c) {
        fields(c.steer_left,c.steer_right,c.throttle,c.brake,c.handbrake,
            c.shift_up,c.shift_down,c.toggle_camera,c.reset_car,c.toggle_duel,c.road_start,
            c.save,c.load,c.toggle_recording,c.toggle_wireframe,c.toggle_lights,c.signal_left,
            c.signal_right,c.exit_game,c.fly_fwd,c.fly_right,c.fly_up,c.fly_yaw,c.fly_pitch);
        for(float x:{c.steer_left,c.steer_right,c.throttle,c.brake,c.handbrake})
            check(x>=0 && x<=1);
    }
    void body(dynamics::Body& b) {
        fields(b.position,b.velocity,b.omega,b.force,b.torque,b.orientation,b.right,b.up,b.forward);
        check(inMap(b.position));
        using namespace dynamics;
        for(Vec3 axis:{b.right,b.up,b.forward})check(std::abs(dot(axis,axis)-1.f)<.02f);
        check(dot(cross(b.right,b.up),b.forward)>.97f);
        check(length(b.velocity)<1.e4f && length(b.omega)<1.e5f);
    }

    void vehicle(Car& c) {
        const auto& original=*spec.player_car_;
        fields(c.position,c.velocity,c.angular_vel,c.yaw,c.body_pitch,c.body_roll,c.forward_speed,
               c.lateral_speed,c.steer_angle,c.wheel_spin_angle,c.is_skidding,c.just_shifted,
               c.collision_impact_speed,c.collision_cooldown,c.direction_,c.indicator_on_,
               c.indicator_time_,c.frame_time_,c.physics_time_,c.solved_time_,c.torque_ready_,
               c.axle_torque_,c.service_brake_,c.use_opening_geometry_,c.garage_launch_);
        check(inMap(c.position) && c.direction_>=-1 && c.direction_<=1 &&
            c.frame_time_>=0 && c.frame_time_<64.f &&
            std::abs(c.physics_time_-c.frame_time_)<.06f &&
            std::abs(c.solved_time_-c.physics_time_)<.06f);
        controls(c.pending_);
        controls(c.axes_);
        controls(c.suspension_input_);
        for(int i=0;i<5;++i)body(c.bodies_[i]);
        for(int i=0;i<4;++i) {
            body(c.displayed_wheels_[i]);
            auto& w=c.wheelMut(i);
            fields(w.steer_angle,w.spin_angle,w.spin_omega,w.compression,w.prev_compression,
                w.normal_load,w.slip_ratio,w.lateral_slip,w.patch_forward,w.patch_lateral,
                w.contact_point,w.trace_right,w.slip_speed,w.trace_opacity,w.trace_v,w.grounded,
                w.in_slip,w.has_prev_skid,w.prev_skid_left,w.prev_skid_right);
        }
        auto& d=c.model.driveline;
        fields(d.motor,d.clutch_rate,d.shaft,d.reverse_pedals,d.phase,d.selected,d.time,d.phase_start,
            d.engine.throttle,d.engine.rpm_,d.engine.clutch_torque_ratio,d.clutch.engagement,
            d.gearbox.current_gear,d.gearbox.shift_timer,c.hud.speed_kmh,c.hud.rpm,c.hud.gear);
        check(d.phase>=0 && d.phase<=3);
        for(int gear:{d.gearbox.current_gear,d.selected,c.hud.gear})
            check(gear>=0 && size_t(gear)<original.model.driveline.gearbox.gear_ratios.size());
        auto& cam=c.camera;
        int view=int(cam.mode);
        number(view);
        check(view>=0 && view<=int(CarCamera::Mode::Chase));
        if(reading)cam.mode=CarCamera::Mode(view);
        const size_t mounts=original.model.onboard_cameras.size();
        index(cam.locator,mounts+1);
        check(cam.mode!=CarCamera::Mode::Onboard || cam.locator<mounts);
        fields(cam.eye,cam.target,cam.right,cam.up,cam.forward,cam.distance,cam.fly_yaw,cam.fly_pitch);
        check(cam.distance>0 && cam.distance<1000);
        expected(original.damage.parts.size());
        for(auto& part:c.damage.parts) {
            number(part.level);
            check(part.level>=0 && part.level<=2);
        }
    }

    void driver(AIAmbientCar& c) {
        fields(c.archetype_idx,c.lane_idx,c.lane_dist_m,c.lateral_offset_m,c.accel,c.decel,
            c.headway,c.current_speed_ms,c.desired_speed_ms,c.position,c.velocity,c.yaw,c.pitch,
            c.roll,c.steer_angle,c.wheel_spin,c.ground_offset,c.active,c.near_camera,c.dynamic,
            c.segment_start,c.segment_end,c.initial_velocity,c.target_velocity,c.start_speed,
            c.acceleration,c.cruise,c.decision_time,c.elapsed,c.start_yaw,c.end_yaw,
            c.start_rotation,c.end_rotation,c.rotation,c.island_id);
        check(c.archetype_idx<spec.traffic_mgr_.archetypes_.size() &&
              c.lane_idx<spec.traffic_mgr_.network_.lanes.size() &&
              (c.island_id==-1 || (c.island_id>=5 && c.island_id<dynamics::Island::maxBodies)));
        for(auto& x:c.driver_pose.m)number(x);
        body(c.rigid);
    }

    template<class Traffic> void traffic(Traffic& t) {
        const auto& base=spec.traffic_mgr_;
        const auto lanes=base.network_.lanes.size();
        expected(lanes);
        expected(base.archetypes_.size());
        expected(base.seed_);
        fields(t.duel,t.traffic_lights_.cycle_time,t.samples_);
        check(t.samples_<=10000000 && (!t.duel || !spec.mega_));
        if constexpr(!std::is_const_v<Traffic>) {
            // The library-specific text representation of mt19937 is
            // different in MSVC and MinGW. Every traffic draw uses two words.
            t.traffic_rng_.seed(base.seed_);
            t.traffic_rng_.discard(2ull*t.samples_);
        }
        count(t.loaded_lanes_,lanes);
        check(t.loaded_lanes_.empty() || t.loaded_lanes_.size()==lanes);
        for(auto& lane:t.loaded_lanes_) { number(lane); check(lane<=1); }
        count(t.cars_,dynamics::Island::maxBodies-5);
        for(auto& ptr:t.cars_) {
            if constexpr(!std::is_const_v<Traffic>) {
                ptr=new AIAmbientCar;
                ptr->rigid.mass=1000.f;
                ptr->rigid.inertia={1000,1000,1000};
            }
            driver(*ptr);
        }
        count(t.driver_order_,t.cars_.size());
        check(t.driver_order_.size()==t.cars_.size());
        std::array<bool,dynamics::Island::maxBodies> used{};
        for(auto& order:t.driver_order_) {
            index(order,t.cars_.size());
            check(!used[order]);
            used[order]=true;
        }
        fields(t.player_race_dist_m_,t.race_length_m_,t.race_start_m_,t.opponent_section_start_m_,
               t.player_race_pos_,t.opponent_gap_m_);
        count(t.race_route_,lanes);
        for(auto& section:t.race_route_) {
            fields(section.lane,section.start);
            check(section.lane<lanes);
        }
        bool rival=bool(t.opponent_car_);
        field(rival);
        if constexpr(!std::is_const_v<Traffic>)t.opponent_car_=nullptr;
        if(!rival)return;
        check(t.duel && !t.race_route_.empty() && t.race_length_m_>0);
        if constexpr(!std::is_const_v<Traffic>) {
            t.opponent_car_=new AIOpponentCar;
            auto& preset=t.opponent_car_->preset;
            if(!base.opponent_presets_.empty())preset=base.opponent_presets_.front();
            else preset.geo_entity_name="Geo_brabus";
        }
        auto& car=*t.opponent_car_;
        driver(car);
        fields(car.target_lateral_offset_m,car.total_race_dist_m,car.is_drifting);
    }

    template<class Game> void scene(Game& g) {
        const size_t n=spec.sectors_.size();
        expected(n);
        auto& transfer=g.transfer_;
        index(transfer.sector,n);
        fields(transfer.detail,transfer.bytes,transfer.staging);
        check(transfer.detail>=-2 && transfer.detail<=2 && transfer.staging<=2);
        for(auto& sector:g.sectors_) {
            int active=sector.active_lod;
            number(active);
            check(active>=-1 && active<=2);
            if constexpr(!std::is_const_v<Game>)g.setSectorDetail(sector,active);
            fields(sector.resident,sector.requested,sector.standby);
            check(sector.resident>=-2 && sector.resident<=2 && sector.requested>=-1 &&
                  sector.requested<=2 && sector.standby>=-2 && sector.standby<=2);
        }
        count(g.visible_sectors_,n);
        std::vector<uint8_t> visible(n);
        for(auto& id:g.visible_sectors_) {
            index(id,n);
            check(!visible[id]);
            visible[id]=1;
        }
        for(size_t i=0;i<n;++i) {
            const auto& sector=g.sectors_[i];
            check(visible[i]==(sector.active_lod>=0));
            for(int lod:{sector.active_lod,sector.resident,sector.requested,sector.standby})
                if(lod>=0)check(spec.sectors_[i].lod_loaded[lod]);
        }

        auto& r=g.render_;
        auto& eye=r.exposure_;
        fields(eye.cones,eye.rods,eye.previousCones,eye.previousRods,eye.averageY,eye.averageS,
               eye.weight,r.signal_,r.lights_,r.wireframe_,r.reflection_face_);
        check(eye.cones>=0 && eye.rods>=0 && eye.weight>=0 && eye.weight<=1 &&
              r.reflection_face_>=0 && r.reflection_face_<6);
        for(auto& track:r.traces_) {
            for(auto* batch:{&track.segments,&track.fading}) {
                count(*batch,1875);
                for(auto& q:*batch)
                    fields(q.p0,q.p1,q.p2,q.p3,q.previous_alpha,q.alpha,q.previous_v,q.v);
            }
        }
        auto& s=g.smoke_sys_;
        fields(g.extra_smoke_,g.smoke_emit_accum_,s.rng_);
        count(s.particles_,TireSmokeSystem::MAX_PARTICLES);
        for(auto& p:s.particles_) {
            fields(p.pos,p.vel,p.radius,p.grow_rate,p.age,p.lifetime,p.angle,p.spin_rate,p.base_alpha);
            check(p.lifetime>0 && p.age>=0);
        }
    }

    template<class Mix> void sound(Mix& m) {
        fields(m.time,m.refreshed,m.gear,m.seed,m.collision_slot,m.frequency,m.offset,m.source);
        check(m.time>=0 && m.refreshed<=m.time && m.gear>=0 && m.gear<8 &&
            m.collision_slot<m.impacts.size() && m.offset>=0 && m.offset<1 && m.frequency<=200000);
        auto voice=[&](auto& v) {
            fields(v.queued,v.playing,v.scheduled,v.base,v.duration,v.gain,v.position,v.starts);
            check(v.queued>=-1 && v.queued<4 && v.playing>=-1 && v.playing<4 &&
                  v.duration>=0 && v.gain>=0 && v.gain<=1);
        };
        voice(m.shift);
        for(auto& v:m.impacts)voice(v);
        for(auto& v:m.tires)voice(v);
    }

    template<class Game> void state(Game& g) {
        expected(spec.isMega()?1:0);
        auto& p=*g.phys_world_;
        fields(g.elapsed_sec_,g.frame_count_,p.sim_time_,p.accumulator_);
        check(g.elapsed_sec_>=0 && p.sim_time_>=0 && p.accumulator_>=0 &&
              p.accumulator_<spec.phys_world_->fixedStep());
        vehicle(*g.player_car_);
        traffic(g.traffic_mgr_);
        sound(g.audio_.mix_);
        scene(g);
        if(reading)check(cursor==data.size());
        check(data.size()+4<=maxBytes);
    }

public:
    explicit DriveArchive(const CEngine& engine):spec(engine) {}

    bool save(const std::filesystem::path& file) {
        data.assign(magic.begin(),magic.end());
        state(spec);
        auto sum=checksum(data,data.size());
        number(sum);
        return replaceFile(file,data);
    }

    void load(CEngine& live,Bytes bytes) {
        data=std::move(bytes);
        check(data.size()>=magic.size()+4 && std::equal(magic.begin(),magic.end(),data.begin()));
        uint32_t sum;
        std::memcpy(&sum,data.data()+data.size()-4,4);
        data.resize(data.size()-4);
        check(checksum(data,data.size())==sum);
        // Parse and validate a whole, detached state first. In particular a
        // bad record at the very end must not move any of the live vehicles.
        reading=true;
        CEngine preview;
        preview.player_car_=new Car;
        preview.phys_world_=new PhysWorld;
        preview.sectors_.resize(spec.sectors_.size());
        preview.player_car_->damage.parts.resize(spec.player_car_->damage.parts.size());
        cursor=magic.size();
        state(preview);
        cursor=magic.size();
        state(live);
        live.rebuildWorldInstances();
        live.player_car_->sound_cues.clear();
        live.audio_.resume();
        auto& render=live.render_;
        render.have_cube_=false;
        render.water_age_=0;
        const auto& c=*live.player_car_;
        const auto v=c.cameraView(live.fov_x_);
        render.setCameraAxes(c.camera.eye,v.forward,v.up,v.fov_x,v.z_near,v.z_far);
        render.setPlayerMesh(c.chassisWorldMatrix());
        render.setPlayer(c.position,c.yaw,c.pedalAxes().brake>.1f,c.hud.gear==0,c.turnLamp());
    }
};

bool CEngine::savePosition(const std::filesystem::path& file) const {
    if(!player_car_ || !phys_world_)return false;
    try {
        return DriveArchive(*this).save(file);
    } catch(const InvalidSave&) { return false; }
}

bool CEngine::loadPosition(const std::filesystem::path& file) {
    if(!player_car_ || !phys_world_)return false;
    try {
        auto bytes=readFile(file);
        std::string_view header(reinterpret_cast<const char*>(bytes.data()),bytes.size());
        if(header.substr(0,magic.size())==magic) {
            DriveArchive(*this).load(*this,std::move(bytes));
            return true;
        }
        // Compatibility with the first SDK's text bookmarks.
        if(bytes.size()>256)return false;
        std::istringstream in{std::string(header)};
        in.imbue(std::locale::classic());
        std::string sig;
        int map;
        Vec3 p; float yaw,ground;
        if(!(in>>sig>>map>>p.x>>p.y>>p.z>>yaw) || sig!="LRC1_BOOKMARK_V1" ||
           map!=int(mega_) || !inMap(p) || !std::isfinite(yaw))return false;
        in>>std::ws;
        if(!in.eof())return false;
        // The garage locator is more than three metres above the floor.
        // A bookmark at the initial drop is a valid legacy save.
        if(have_start_ && p.x==level_start_.x && p.y==level_start_.y && p.z==level_start_.z)
            player_car_->spawnAtLocator(level_start_,yaw,mega_,opening_eye_);
        else {
            if(!phys_world_->sampleGroundHeight(p.x,p.z,p.y+.25f,ground) ||
               std::abs(p.y-ground)>4.f)return false;
            player_car_->resetAt({p.x,ground+.35f,p.z},yaw);
        }
        traffic_mgr_.resetOpponentNearPlayer(player_car_->position,yaw,phys_world_.get());
        audio_.reset();
        smoke_sys_.clear();
        render_.clearSkidMarks();
        return true;
    } catch(const InvalidSave&) { return false; }
}
} // namespace artyshock
