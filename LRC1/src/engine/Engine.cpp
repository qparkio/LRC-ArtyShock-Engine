#include "Engine.hpp"
#include "ShadowBounds.hpp"
#include "../core/TypeRegistry.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <map>

namespace artyshock {
namespace {

std::string normalize_path_key(std::string s) {
    for (char& c : s) {
        if (c == '/') c = '\\';
        else c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s;
}

bool isIdentityMat4(const Mat4& m) {
    const float id[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
    for (int i = 0; i < 16; ++i) {
        if (std::abs(m.m[i] - id[i]) > 1e-4f) return false;
    }
    return true;
}

uint32_t rd_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

float rd_f32(const uint8_t* p) {
    uint32_t u = rd_u32(p);
    float f = 0.0f;
    std::memcpy(&f, &u, 4);
    return f;
}

bool readName(const std::vector<uint8_t>& data,size_t& pos,size_t end,std::string& value) {
    if(end>data.size() || pos>=end)return false;
    size_t size=data[pos++];
    if(pos+size>end)return false;
    value.assign(reinterpret_cast<const char*>(data.data()+pos),size);
    pos+=size;
    return true;
}

const LoadedResource* findSuffixFile(const ResPack& pack, const std::string& suffix_low) {
    for (const auto& r : pack.resources()) {
        if (r.type != ResourceType::ResFile) continue;
        std::string key = normalize_path_key(r.name);
        if (key.size() >= suffix_low.size() &&
            key.compare(key.size() - suffix_low.size(), suffix_low.size(), suffix_low) == 0) {
            return &r;
        }
    }
    return nullptr;
}

const GeoMeshData* findGeoByPath(const std::unordered_map<std::string, GeoMeshData>& geos,
                                 const std::string& path) {
    std::string k = normalize_path_key(path);
    auto it = geos.find(k);
    if (it != geos.end()) return &it->second;
    for (const auto& [gk, gv] : geos) {
        if (gk.size() >= k.size() && gk.compare(gk.size() - k.size(), k.size(), k) == 0)
            return &gv;
    }
    return nullptr;
}

void collectMeshNodesRecursive(const StateSceneNode& node, const Mat4& parent_mat,
                               std::vector<std::pair<StateSceneNode, Mat4>>& out_meshes) {
    Mat4 world = multiplyMat4(node.local_matrix, parent_mat);
    if (node.class_name == "Mesh" && !node.mesh_scene_path.empty()) {
        out_meshes.emplace_back(node, world);
    }
    for (const auto& ch : node.children) {
        collectMeshNodesRecursive(ch, world, out_meshes);
    }
}

float sectorDistance(const Vec3& p, const Vec3& c, const Vec3& h) {
    // Surface distance to the bounding sphere of the level_loc box.
    float x=p.x-c.x, y=p.y-c.y, z=p.z-c.z;
    return std::sqrt(x*x+y*y+z*z)-std::sqrt(h.x*h.x+h.y*h.y+h.z*h.z);
}

} // namespace

void TireSmokeSystem::emitPuff(const Vec3& contact_pos, const Vec3& car_vel, float intensity) {
    if (particles_.size() >= MAX_PARTICLES) return;
    rng_ = rng_ * 1664525u + 1013904223u;
    auto rf = [&]() -> float {
        rng_ = rng_ * 1664525u + 1013904223u;
        return static_cast<float>(rng_ & 0xFFFFu) * (1.0f / 65535.0f);
    };

    TireSmokeParticle p;
    p.pos = {
        contact_pos.x + (rf() - 0.5f) * 0.18f,
        contact_pos.y + 0.10f + rf() * 0.08f,
        contact_pos.z + (rf() - 0.5f) * 0.18f
    };
    p.vel = {
        car_vel.x * 0.22f + (rf() - 0.5f) * 1.4f,
        0.75f + rf() * 0.65f,
        car_vel.z * 0.22f + (rf() - 0.5f) * 1.4f
    };
    p.radius = 0.20f + rf() * 0.12f;
    p.grow_rate = 0.85f + rf() * 0.45f;
    p.age = 0.0f;
    p.lifetime = 0.95f + rf() * 0.55f;
    p.angle = rf() * 6.2831853f;
    p.spin_rate = (rf() - 0.5f) * 2.2f;
    p.base_alpha = std::clamp(intensity * 0.44f, 0.16f, 0.52f);
    particles_.push_back(p);
}

void TireSmokeSystem::update(float dt) {
    float h = std::clamp(dt, 0.0f, 0.1f);
    float drag = std::exp(-2.1f * h);
    size_t write = 0;
    for (size_t i = 0; i < particles_.size(); ++i) {
        auto p = particles_[i];
        p.age += h;
        if (p.age >= p.lifetime) continue;
        p.vel.x *= drag;
        p.vel.z *= drag;
        p.vel.y = p.vel.y * drag + 0.35f * h;
        p.pos.x += p.vel.x * h;
        p.pos.y += p.vel.y * h;
        p.pos.z += p.vel.z * h;
        p.radius += p.grow_rate * h;
        p.angle += p.spin_rate * h;
        particles_[write++] = p;
    }
    particles_.resize(write);
}

void TireSmokeSystem::buildRenderSprites(std::vector<SmokeParticleSprite>& out_sprites) const {
    out_sprites.clear();
    out_sprites.reserve(particles_.size());
    for (const auto& p : particles_) {
        float t = p.age / std::max(0.01f, p.lifetime);
        float fade_in  = std::min(1.0f, t * 5.0f);
        float fade_out = (1.0f - t) * (1.0f - t);
        out_sprites.push_back(SmokeParticleSprite{
            p.pos, p.radius, p.base_alpha * fade_in * fade_out, p.angle
        });
    }
}

bool CEngine::initialize(void* hwnd, const std::filesystem::path& root_dir, bool load_full_city, bool mute) {
    if(player_car_ || !packs_.empty())shutdown();
    elapsed_sec_=0;
    frame_count_=0;
    decoded_geo_count_=total_world_tris_=total_instanced_nodes_=0;
    transfer_={};
    root_dir_ = root_dir;
    mega_ = std::filesystem::exists(root_dir / "pc/sm2/mega_loc_01_H.pak");
    if (!std::filesystem::exists(root_dir / "pc/sm2/ctxGlob.pak")) return false;
    registerAllOriginalClasses();

    uint32_t width = 1280, height = 720;
    if (!render_.initialize(hwnd, width, height, false, mega_)) return false;
    audio_.initialize(mute ? nullptr : hwnd);

    have_start_ = false;
    traffic_mgr_.duel = false;
    entities_.clear();
    scenes_.terminate();

    auto settings_p = root_dir_ / "settings.bin";
    if (std::filesystem::exists(settings_p)) {
        input_.loadSettings(settings_p);
        audio_.setMasterVolume(input_.masterVolume());
    }

    auto pc_dir = root_dir_ / "pc";
    sm2_dir_ = pc_dir / "sm2";
    if (!std::filesystem::exists(sm2_dir_) && std::filesystem::exists(pc_dir / "ffp")) {
        sm2_dir_ = pc_dir / "ffp";
    }

    std::unordered_map<std::string, GeoMeshData> tmp_geos;

    // 1. Startup contexts + tech.bin global state pool (357 state objects!)
    auto boot=loadPakResources(pc_dir/"startup.pak",tmp_geos);
    const auto* definitions=boot?findSuffixFile(*boot,"entity.bin"):nullptr;
    if(!definitions || !entities_.catalog.read(definitions->payload) || !entities_.execCmds("startup"))
        return false;
    phys_world_=entities_.find<PhysWorld>("glob\\PhysWorld");
    player_car_=entities_.find<Car>("glob\\Car2112");
    level_=entities_.find<Level>("glob\\Level");
    trace_=entities_.find<WheelTrace>("glob\\wheelTrace");
    if(!phys_world_ || !player_car_ || !level_ || !trace_)return false;
    player_car_->events=&entities_;
    level_->level_name=entities_.named("glob\\Level")->template_name;
    phys_world_->setTireShape(mega_?PhysWorld::TireShape::Sphere:PhysWorld::TireShape::Tread);
    if (std::filesystem::exists(sm2_dir_ / "startup.pak")) {
        auto st_pack = loadPakResources(sm2_dir_ / "startup.pak", tmp_geos);
        if (st_pack) {
            if (const auto* tb = findSuffixFile(*st_pack, "tech.bin")) {
                render_.loadTechBin(tb->payload);
            }
        }
    }

    // 2. Global context (Car2112 + Geo2112 + 8 traffic archetypes + TOpponent + roads.rff + trace1.rff)
    if (std::filesystem::exists(sm2_dir_ / "ctxGlob.pak")) {
        std::unordered_map<std::string, GeoMeshData> glob_geos;
        auto pack = loadPakResources(sm2_dir_ / "ctxGlob.pak", glob_geos);
        if (pack) processGlobalContext(*pack, glob_geos);
    }

    if(!player_car_->loaded_authentic_params || !phys_world_->roadMaterial())return false;

    // 3. Level 1 context (skybox, water, HDR sun/ambient lights, loc_01..15 OBB bounds & LOD thresholds)
    std::map<std::string, CitySectorSlot> sector_map;
    if (std::filesystem::exists(sm2_dir_ / "ctxLevel1.pak")) {
        std::unordered_map<std::string, GeoMeshData> lvl_geos;
        auto pack = loadPakResources(sm2_dir_ / "ctxLevel1.pak", lvl_geos);
        if (pack) {
            processLevelContext(*pack, lvl_geos);
            for (const auto& s : sectors_) sector_map[s.loc_id] = s;
        }
    }

    if(level_->bands.empty())return false;

    // 4. Discover & stream city location sector .pak files (_H, _M, _L)
    if (load_full_city && std::filesystem::exists(sm2_dir_)) {
        for (const auto& entry : std::filesystem::directory_iterator(sm2_dir_)) {
            if (!entry.is_regular_file() || entry.path().extension() != ".pak") continue;
            std::string stem = entry.path().stem().string();
            size_t loc_pos = stem.find("loc_");
            if (loc_pos == std::string::npos || stem.size() < 3) continue;
            std::string suf = stem.substr(stem.size() - 2);
            int lod = (suf == "_H") ? 0 : (suf == "_M") ? 1 : (suf == "_L") ? 2 : -1;
            if (lod < 0) continue;

            std::string loc_id = stem.substr(loc_pos, (stem.size() - 2) - loc_pos);
            for (char& c : loc_id) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            auto& slot = sector_map[loc_id];
            if (slot.loc_id.empty()) slot.loc_id = loc_id;
            slot.pak_paths[lod] = entry.path();
        }

        sectors_.clear();
        for (auto& [k, slot] : sector_map) {
            if (!slot.pak_paths[0].empty() || !slot.pak_paths[1].empty() || !slot.pak_paths[2].empty()) {
                sectors_.push_back(std::move(slot));
            }
        }

        std::unique_ptr<PhysWorld> opening;
        if (!mega_ && !sectors_.empty() && std::all_of(sectors_.begin(),sectors_.end(),
                [](const CitySectorSlot& s){ return !s.pak_paths[1].empty() && !s.pak_paths[2].empty(); })) {
            opening=std::make_unique<PhysWorld>();
            auto db=entities_.find<MaterialDB>("glob\\MaterialDB");
            if(!db || !db->materials.count("asphalt"))return false;
            opening->setRoadMaterial(db->materials.at("asphalt"));
            opening->setGravity(phys_world_->gravity());
            opening->setFixedStep(phys_world_->fixedStep());
        }
        for (auto& sec : sectors_) {
            // The garage has only H. In the city the low-detail mesh is
            // present during the initial drop and M is the near surface.
            if (opening && !ensureSectorLodLoaded(sec,2,opening.get()))return false;
            const int near_lod=(!mega_ && !sec.pak_paths[1].empty()) ? 1 :
                           !sec.pak_paths[0].empty() ? 0 : !sec.pak_paths[1].empty() ? 1 : 2;
            if (!ensureSectorLodLoaded(sec,near_lod,phys_world_.get()))return false;
        }
        // The archive streams asynchronously. Two simulated seconds
        // reproduce the transition window measured on the launch route.
        if (opening && opening->collisionTreeCount()==sectors_.size())
            phys_world_->setOpeningGeometry(std::move(opening),2.f);
    }

    Vec3 spawn_pos = phys_world_->findSpawnPoint();
    float spawn_yaw = start_yaw_;
    if (have_start_) {
        float ground = 0;
        if (!phys_world_->sampleGroundHeight(level_start_.x,level_start_.z,level_start_.y,ground)) return false;
        spawn_pos = {level_start_.x, ground + .35f, level_start_.z};
        phys_world_->setPreferredSpawn(spawn_pos);
    } else if (traffic_mgr_.findPlayerSpawnOnRoad(phys_world_.get(), spawn_pos, spawn_yaw)) {
        phys_world_->setPreferredSpawn(spawn_pos);
    }
    player_car_->camera.distance=camera_distance_;
    if (have_start_) player_car_->spawnAtLocator(level_start_,spawn_yaw,mega_,opening_eye_);
    else player_car_->resetAt(spawn_pos, spawn_yaw);

    // The SDK duel is opt-in. The original opening view has only ambient traffic.
    traffic_mgr_.spawnInitialTraffic(player_car_->position, spawn_yaw, phys_world_.get());

    updateSectorLODs({},0,true);
    meterOpening(false);
    updateSectorLODs(player_car_->camera.eye,0);
    meterOpening(true);
    std::fprintf(stdout,"Root: %s, car=%d, wheels=%zu/%zu/%zu/%zu, start=(%.2f %.2f %.2f), rootStart=%d\n",
                 mega_ ? "MEGA" : "Frunze", int(bool(car_chassis_gpu_)),car_corner_wheels_gpu_[0].size(),
                 car_corner_wheels_gpu_[1].size(),car_corner_wheels_gpu_[2].size(),car_corner_wheels_gpu_[3].size(),
                 spawn_pos.x,spawn_pos.y,spawn_pos.z,int(have_start_));
    return ready() && phys_world_->roadTriangleCount()>0 && player_car_->loaded_authentic_params;
}

Ptr<ResPack> CEngine::loadPakResources(const std::filesystem::path& pak_path,
                                       std::unordered_map<std::string, GeoMeshData>& out_geos) {
    Ptr<ResPack> pack(new ResPack());
    std::string err;
    if (!pack->loadFromFile(pak_path, &err)) {
        return Ptr<ResPack>{};
    }

    for (const auto& r : pack->resources()) {
        if (r.type == ResourceType::ResImage) {
            render_.createTextureFromArtTex(r.name, r.payload);
        } else if (r.type == ResourceType::ResFont) {
            render_.registerFont(r);
        } else if (r.type == ResourceType::ResTech) {
            render_.registerTechnique(r);
        } else if (r.type == ResourceType::ResSound) {
            audio_.registerSoundBank(r);
        }
    }

    for (const auto& r : pack->resources()) {
        if (r.type != ResourceType::ResGeo || r.payload.empty()) continue;
        ResGeo geo;
        if (geo.load(r)) {
            ++decoded_geo_count_;
            out_geos[normalize_path_key(r.name)] = std::move(geo.mesh);
        }
    }

    packs_.push_back(pack);
    return pack;
}

void CEngine::processGlobalContext(const ResPack& pack,
                                   const std::unordered_map<std::string, GeoMeshData>& geos) {
    if (const auto* rff1 = findSuffixFile(pack, "roads.rff")) {
        traffic_mgr_.addRffNetwork(rff1->payload, false);
    }
    if (const auto* rff2 = findSuffixFile(pack, "trace1.rff")) {
        traffic_mgr_.addRffNetwork(rff2->payload, true);
    }

    const auto* ent_res = findSuffixFile(pack, "_entity.bin");
    const auto* st_res  = findSuffixFile(pack, "_states.bin");
    std::vector<EntityStateSlice> slices;
    if (ent_res && st_res && parseEntityBinSlices(ent_res->payload, slices)) {
        const auto& sb = st_res->payload;

        auto db=entities_.find<MaterialDB>("glob\\MaterialDB");
        const auto* defs=entities_.catalog.find("Material");
        auto data=std::find_if(slices.begin(),slices.end(),[](auto& sl){return sl.name=="Material";});
        auto list=std::find_if(slices.begin(),slices.end(),[](auto& sl){return sl.name=="MaterialDB";});
        if(!db || !defs || data==slices.end() || list==slices.end() ||
           !db->load(sb,*list,*data,*defs) || !db->materials.count("asphalt"))return;
        phys_world_->setRoadMaterial(db->materials.at("asphalt"));

        for (const auto& sl : slices) {
            if(sl.state_offsets.empty() || sl.end_offset>sb.size())continue;
            if(sl.name=="CarHUD") {
                size_t pos=sl.state_offsets.front().second;
                for(auto& image:player_car_->hud.images)
                    if(!readName(sb,pos,sl.end_offset,image))return;
                render_.configureDials(player_car_->hud.images);
            } else if(sl.name=="wTrace") {
                size_t pos=sl.state_offsets.front().second;
                if(pos+8>sl.end_offset)return;
                trace_->limit=rd_u32(sb.data()+pos);
                trace_->fade=rd_u32(sb.data()+pos+4);
                pos+=8;
                if(!readName(sb,pos,sl.end_offset,trace_->material) || pos+12>sl.end_offset)return;
                trace_->tile_width=rd_f32(sb.data()+pos);
                trace_->u_min=rd_f32(sb.data()+pos+4);
                trace_->u_alt=rd_f32(sb.data()+pos+8);
                render_.configureTrace(trace_->material,trace_->tile_width,trace_->u_min);
            } else if (sl.name == "PhysWorld") {
                size_t off = sl.state_offsets.front().second;
                if (off + 16 <= sl.end_offset) {
                    Vec3 g{rd_f32(sb.data() + off), rd_f32(sb.data() + off + 4), rd_f32(sb.data() + off + 8)};
                    float step_h = rd_f32(sb.data() + off + 12);
                    phys_world_->setGravity(g);
                    phys_world_->setFixedStep(step_h);
                }
            } else if (sl.name == "camera" && !sl.state_offsets.empty() && sl.end_offset <= sb.size()) {
                size_t off = sl.state_offsets.front().second;
                if (off + 36 <= sl.end_offset) {
                    const auto* c = sb.data() + off + 24;
                    fov_x_ = std::clamp(rd_f32(c-20),.5f,2.f);
                    camera_distance_ = std::clamp(rd_f32(c-16),2.f,20.f);
                    opening_eye_ = {rd_f32(c),rd_f32(c+4),rd_f32(c+8)};
                }
            } else if (sl.name=="CarPhysDB" && !sl.state_offsets.empty()) {
                auto db=entities_.find<BinScriptDB>("glob\\CarPhysDB");
                if(!db || !db->load(sb,sl.state_offsets.front().second,sl.end_offset))return;
            } else if (sl.name == "Car2112") {
                // loc: row-major 3x3 rotation followed by world position and flags.
                // A level-specific start locator, when present, takes precedence.
                for (const auto& [id,off] : sl.state_offsets) {
                    if (id != 2 || size_t(off)+52 > sl.end_offset || sl.end_offset > sb.size()) continue;
                    const auto* m = sb.data() + off;
                    level_start_ = {rd_f32(m+36),rd_f32(m+40),rd_f32(m+44)};
                    start_yaw_ = std::atan2(rd_f32(m+24),rd_f32(m+32));
                    have_start_ = true;
                }
                if (player_car_->model.loadFromCar2112States(sb, sl)) {
                    player_car_->loaded_authentic_params = true;
                }
            } else if (sl.name == "TBubble" || sl.name == "TCar") {
                traffic_mgr_.loadTrafficSettings(sb,sl);
            } else if (sl.name == "TOpponent") {
                traffic_mgr_.loadOpponentPresets(sb, sl);
            } else if (sl.name == "Geo2112") {
                StateSceneNode root;
                if (parseStateSceneTree(sb, sl, root)) {
                    scenes_.initialize(root);
                    player_car_->model.applyGeoHierarchy(root);

                    for (const auto& ch : root.children) {
                        std::string low = normalize_path_key(ch.name);
                        if (ch.class_name == "Mesh" && low == "chassis") {
                            if (const auto* g = findGeoByPath(geos, ch.mesh_scene_path)) {
                                auto& model=player_car_->model;
                                const auto offset=model.chassis.mesh_offset;
                                model.chassis.hull.fit(offset,*g);
                                if (mega_) {
                                    auto stock = *g;
                                    stock.selectGarageBody(player_car_->damage,offset);
                                    car_chassis_gpu_ = render_.uploadGeoMesh(stock,false,ch.mesh_vrtdiff_key);
                                } else {
                                    car_chassis_gpu_ = render_.uploadGeoMesh(*g,false,ch.mesh_vrtdiff_key);
                                }
                            }
                        } else if (low == "suspfl" || low == "suspfr" || low == "susprl" || low == "susprr") {
                            int corner = (low == "suspfl") ? 0 : (low == "suspfr") ? 1 : (low == "susprl") ? 2 : 3;
                            auto collect=[&](auto& recur,const StateSceneNode& node,
                                             const Mat4& parent,bool spins)->void {
                                const auto tag=normalize_path_key(node.name);
                                if(tag=="wheelbase")spins=false;
                                if(tag=="wheel")spins=true;
                                const auto local=multiplyMat4(node.local_matrix,parent);
                                if(node.class_name=="Mesh" && !node.mesh_scene_path.empty()) {
                                    if(const auto* g=findGeoByPath(geos,node.mesh_scene_path)) {
                                        auto gm=render_.uploadGeoMesh(*g,false,node.mesh_vrtdiff_key);
                                        if(gm)car_corner_wheels_gpu_[corner].push_back({gm,local,spins});
                                    }
                                }
                                for(const auto& child:node.children)recur(recur,child,local,spins);
                            };
                            for(const auto& sub:ch.children)collect(collect,sub,Mat4{},true);
                        }
                    }
                }
            } else if (sl.name.rfind("Geo_", 0) == 0) {
                StateSceneNode root;
                if (parseStateSceneTree(sb, sl, root)) {
                    TrafficArchetype arch;
                    arch.id = sl.name.substr(4);
                    for (const auto& ch : root.children) {
                        std::string low = normalize_path_key(ch.name);
                        if (ch.class_name == "Mesh" && low.find("body") != std::string::npos) {
                            if (const auto* g = findGeoByPath(geos, ch.mesh_scene_path)) {
                                arch.body_mesh = render_.uploadGeoMesh(*g, false, ch.mesh_vrtdiff_key);
                                if (arch.body_mesh) arch.body_mesh->receives_sun_shadow=false;
                                arch.body_local_mat = ch.local_matrix;
                                arch.half_width=.5f*g->bbox_extents.x;
                                arch.half_length=.5f*g->bbox_extents.z;
                                arch.center={g->bbox_center.x+ch.local_matrix.m[12],g->bbox_center.y+ch.local_matrix.m[13],
                                             g->bbox_center.z+ch.local_matrix.m[14]};
                                arch.half_height=.5f*(arch.center.y+.5f*g->bbox_extents.y);
                                arch.center.y=arch.half_height;
                            }
                        } else if (low == "suspfl" || low == "suspfr" || low == "susprl" || low == "susprr") {
                            int corner = (low == "suspfl") ? 0 : (low == "suspfr") ? 1 : (low == "susprl") ? 2 : 3;
                            arch.wheel_mounts[corner] = {
                                ch.local_matrix.m[12], ch.local_matrix.m[13], ch.local_matrix.m[14]
                            };
                            arch.wheel_radius = std::clamp(std::abs(ch.local_matrix.m[13]), 0.25f, 0.42f);
                            std::vector<std::pair<StateSceneNode, Mat4>> wmeshes;
                            for (const auto& sub : ch.children) {
                                collectMeshNodesRecursive(sub, Mat4{}, wmeshes);
                            }
                            for (const auto& [mnode, lmat] : wmeshes) {
                                if (const auto* g = findGeoByPath(geos, mnode.mesh_scene_path)) {
                                    auto gm = render_.uploadGeoMesh(*g, false, mnode.mesh_vrtdiff_key);
                                    if (gm) {
                                        gm->receives_sun_shadow=false;
                                        arch.wheel_parts[corner].push_back(TrafficWheelPart{gm, lmat});
                                    }
                                }
                            }
                        }
                    }
                    if (!arch.wheel_parts[0].empty()) {
                        for (int c = 1; c < 4; ++c) {
                            if (arch.wheel_parts[c].empty()) arch.wheel_parts[c] = arch.wheel_parts[0];
                        }
                    }
                    // Use the transformed rolling radius of the front wheel.
                    // Multi-part wheels can include a scaled rim and brake.
                    float radius=0.f;
                    for(const auto& part:arch.wheel_parts[0]) {
                        const auto& d=part.mesh->bbox_extents;
                        const float* t=part.local_mat.m;
                        radius=std::max(radius,.5f*(std::abs(t[1])*d.x+std::abs(t[5])*d.y+std::abs(t[9])*d.z));
                    }
                    if(radius>0.f)arch.wheel_radius=radius;
                    arch.ground_offset=std::max(0.f,radius-arch.wheel_mounts[0].y);
                    arch.center.y-=.5f*arch.ground_offset;
                    arch.half_height+=.5f*arch.ground_offset;
                    arch.wheelbase=std::abs(arch.wheel_mounts[0].z-arch.wheel_mounts[2].z);
                    traffic_mgr_.registerArchetype(std::move(arch));
                }
            }
        }
    }

    if (!car_chassis_gpu_) {
        for (const auto& [k, g] : geos) {
            if (k.find("2110\\chassis") != std::string::npos || k.find("chassis") != std::string::npos) {
                car_chassis_gpu_ = render_.uploadGeoMesh(g, false);
                break;
            }
        }
    }
    if (car_corner_wheels_gpu_[0].empty()) {
        for (const auto& [k, g] : geos) {
            if (k.find("2110\\suspfl_wheelbase_wheel") != std::string::npos) {
                auto gm = render_.uploadGeoMesh(g, false);
                if (gm) {
                    for (int c = 0; c < 4; ++c) {
                        car_corner_wheels_gpu_[c].push_back({gm, Mat4{}});
                    }
                }
            }
        }
    }
}

void CEngine::processLevelContext(const ResPack& pack,
                                  const std::unordered_map<std::string, GeoMeshData>& geos) {
    const auto* ent_res = findSuffixFile(pack, "_entity.bin");
    const auto* st_res  = findSuffixFile(pack, "_states.bin");
    std::vector<EntityStateSlice> slices;
    bool handled_sky = false;
    bool handled_water = false;

    if (ent_res && st_res && parseEntityBinSlices(ent_res->payload, slices)) {
        const auto& sb = st_res->payload;
        for (const auto& sl : slices) {
            if (sl.name == "waterScn") {
                StateSceneNode root;
                if (parseStateSceneTree(sb, sl, root)) {
                    std::vector<std::pair<StateSceneNode, Mat4>> wms;
                    collectMeshNodesRecursive(root, Mat4{}, wms);
                    for (const auto& [mn, wm] : wms) {
                        if (const auto* g = findGeoByPath(geos, mn.mesh_scene_path)) {
                            total_world_tris_ += g->indices.size() / 3;
                            auto gm = render_.uploadGeoMesh(*g, false, mn.mesh_vrtdiff_key);
                            if (gm) {
                                render_.setWaterMesh(gm, wm);
                                handled_water = true;
                            }
                        }
                    }
                }
            } else if (sl.name.rfind("Scene:", 0) == 0) {
                StateSceneNode root;
                if (parseStateSceneTree(sb, sl, root)) {
                    scenes_.initialize(root);
                    Vec3 amb{127.4f, 136.9f, 171.4f};
                    Vec3 dir_col{467.8f, 466.7f, 301.6f};
                    Vec3 sun_dir{-0.45f, -0.78f, 0.42f};
                    bool got_lights = false;

                    for (const auto& ch : root.children) {
                        if(ch.class_name=="Locator" || ch.name=="start")
                            level_->locators[ch.name]=ch.local_matrix;
                        if (ch.name == "start") {
                            level_start_ = {ch.local_matrix.m[12], ch.local_matrix.m[13], ch.local_matrix.m[14]};
                            start_yaw_ = std::atan2(ch.local_matrix.m[8],ch.local_matrix.m[10]);
                            have_start_ = true;
                        } else if (ch.tag1 == "level_loc") {
                            CitySectorSlot slot;
                            slot.loc_id = normalize_path_key(ch.name);
                            slot.root_transform = ch.local_matrix;
                            slot.root_is_identity = isIdentityMat4(ch.local_matrix);
                            for (const auto& bch : ch.children) {
                                if (bch.name.rfind("bound", 0) == 0) {
                                    Mat4 bw = multiplyMat4(bch.local_matrix, ch.local_matrix);
                                    slot.bound_center = {bw.m[12], bw.m[13], bw.m[14]};
                                    slot.bound_half_extents = {
                                        std::sqrt(bw.m[0]*bw.m[0] + bw.m[1]*bw.m[1] + bw.m[2]*bw.m[2]),
                                        std::sqrt(bw.m[4]*bw.m[4] + bw.m[5]*bw.m[5] + bw.m[6]*bw.m[6]),
                                        std::sqrt(bw.m[8]*bw.m[8] + bw.m[9]*bw.m[9] + bw.m[10]*bw.m[10])
                                    };
                                    slot.has_bound = true;
                                }
                            }
                            sectors_.push_back(std::move(slot));
                        } else if (ch.tag1 == "level_env" || ch.name == "sky") {
                            for (const auto& env_ch : ch.children) {
                                if (env_ch.class_name == "Mesh") {
                                    if (const auto* g = findGeoByPath(geos, env_ch.mesh_scene_path)) {
                                        total_world_tris_ += g->indices.size() / 3;
                                        auto gm = render_.uploadGeoMesh(*g, false, env_ch.mesh_vrtdiff_key);
                                        float sc = std::max(100.0f, std::abs(env_ch.local_matrix.m[0]));
                                        render_.setSkyMesh(gm, sc);
                                        handled_sky = true;
                                    }
                                } else if (env_ch.class_name == "Light") {
                                    if (env_ch.tag1.find("ambient") != std::string::npos || env_ch.name == "ambient") {
                                        amb = env_ch.light_rgb;
                                        got_lights = true;
                                    } else {
                                        dir_col = env_ch.light_rgb;
                                        // A directional Light points along the local X axis.
                                        const float* m=env_ch.local_matrix.m;
                                        sun_dir = {m[0],m[1],m[2]};
                                        got_lights = true;
                                    }
                                }
                            }
                        }
                    }
                    if (got_lights) {
                        render_.setSceneLighting(amb, dir_col, sun_dir);
                    }
                }
            } else if(sl.name==level_->level_name && !sl.state_offsets.empty() && sl.end_offset<=sb.size()) {
                // Ordered LOD names followed by (preload,display) pairs.
                // Asset presence alone is insufficient: Frunze ships H
                // meshes while its level state asks only for L and M.
                size_t pos=sl.state_offsets.front().second;
                if(pos+4>sl.end_offset)return;
                uint32_t n=rd_u32(sb.data()+pos);
                pos+=4;
                if(!n || n>3)return;
                std::vector<std::string> names(n);
                for(auto& key:names)if(!readName(sb,pos,sl.end_offset,key))return;
                if(pos+4+8*n>sl.end_offset || rd_u32(sb.data()+pos)!=2*n)return;
                pos+=4;
                for(uint32_t i=0;i<n;++i,pos+=8) {
                    const float pre=rd_f32(sb.data()+pos),display=rd_f32(sb.data()+pos+4);
                    if(!(pre>display && display>0 && pre<=10000.f))return;
                    const int detail=names[i]=="H"?0:names[i]=="M"?1:names[i]=="L"?2:-1;
                    if(detail<0 || (i && pre>level_->bands.back().display))return;
                    level_->bands.push_back({detail,pre,display});
                }
                level_->detail_names=std::move(names);
                if(!readName(sb,pos,sl.end_offset,level_->scene_name))return;
            }
        }
    }

    for (const auto& [k, g] : geos) {
        if (!handled_sky && k.find("sky") != std::string::npos) {
            total_world_tris_ += g.indices.size() / 3;
            render_.setSkyMesh(render_.uploadGeoMesh(g, false), 2000.0f);
        } else if (!handled_water && k.find("water") != std::string::npos) {
            total_world_tris_ += g.indices.size() / 3;
            render_.setWaterMesh(render_.uploadGeoMesh(g, false), Mat4{});
        }
    }
}

bool CEngine::ensureSectorLodLoaded(CitySectorSlot& sec, int lod_idx, PhysWorld* collision) {
    if (lod_idx < 0 || lod_idx > 2) return false;
    if (sec.lod_loaded[lod_idx]) return true;
    if (sec.pak_paths[lod_idx].empty() || !std::filesystem::exists(sec.pak_paths[lod_idx])) return false;

    std::unordered_map<std::string, GeoMeshData> loc_geos;
    auto pack = loadPakResources(sec.pak_paths[lod_idx], loc_geos);
    if (!pack) return false;

    bool built_from_states = false;

    const auto* ent_res = findSuffixFile(*pack, "_entity.bin");
    const auto* st_res  = findSuffixFile(*pack, "_states.bin");
    std::vector<EntityStateSlice> slices;
    if (ent_res && st_res && parseEntityBinSlices(ent_res->payload, slices)) {
        for(const auto& sl:slices) {
            if(sl.name.rfind("Location:",0)!=0 || sl.state_offsets.empty())continue;
            if(!sec.location) {
                sec.location=entities_.newEntity(sl.name,sl.name,{});
                if(!sec.location)return false;
                auto location=entities_.find<Location>(sl.name);
                if(!location)return false;
                location->location_path=sl.name;
                level_->locations.push_back(location);
            }
            size_t pos=sl.state_offsets.front().second;
            if(!readName(st_res->payload,pos,sl.end_offset,sec.scene_keys[lod_idx]))return false;
        }
        for (const auto& sl : slices) {
            if (sl.name.rfind("Scene:", 0) != 0) continue;
            if(!sec.scene_keys[lod_idx].empty() && sec.scene_keys[lod_idx]!=sl.name)continue;
            StateSceneNode root;
            if (!parseStateSceneTree(st_res->payload, sl, root)) continue;

            std::vector<std::pair<StateSceneNode, Mat4>> mesh_nodes;
            collectMeshNodesRecursive(root, sec.root_transform, mesh_nodes);
            const auto first=scenes_.nodes.size();
            if(scenes_.initialize(root,sec.root_transform) && collision==phys_world_.get()) {
                for(size_t i=first;i<scenes_.nodes.size();++i) {
                    auto* light=dynamic_cast<const LightNode*>(scenes_.nodes[i].get());
                    if(light && light->type==2 && light->intensity>0)
                        render_.addPointLight({light->worldPosition(),light->radiance(),light->attenuation});
                }
            }
            if (mesh_nodes.empty()) continue;

            built_from_states = true;
            // Each GEO owns one vertex-light stream within this level of
            // detail. Scene nodes sharing a GEO write that same stream in
            // traversal order. All instances therefore see the final write.
            std::unordered_map<const GeoMeshData*, std::string> lightKeys;
            std::unordered_map<const GeoMeshData*, Ptr<GpuMesh>> uploaded;
            for (const auto& [mn, transform] : mesh_nodes) {
                if (auto* g = findGeoByPath(loc_geos, mn.mesh_scene_path))
                    if (!mn.mesh_vrtdiff_key.empty()) lightKeys[g]=mn.mesh_vrtdiff_key;
            }
            for (const auto& [mn, world_mat] : mesh_nodes) {
                const auto* g = findGeoByPath(loc_geos, mn.mesh_scene_path);
                if (!g) continue;

                auto& gm=uploaded[g];
                if (!gm) gm=render_.uploadGeoMesh(*g, false, lightKeys[g]);
                if (!gm) continue;
                bool ident = isIdentityMat4(world_mat);
                sec.lod_instances[lod_idx].push_back(WorldMeshInstance{gm, world_mat, ident});

                if (collision) {
                    total_world_tris_ += g->indices.size() / 3;
                    ++total_instanced_nodes_;
                    std::string low_p = normalize_path_key(mn.mesh_scene_path);
                    if (low_p.find("tree") == std::string::npos) {
                        collision->addStaticWorldMesh(*g, ident ? nullptr : &world_mat);
                    }
                }
            }
        }
    }

    if (!built_from_states) {
        for (const auto& [k, g] : loc_geos) {
            auto gm = render_.uploadGeoMesh(g, false);
            if (!gm) continue;
            sec.lod_instances[lod_idx].push_back(
                WorldMeshInstance{gm, sec.root_transform, sec.root_is_identity});
            if (collision) {
                total_world_tris_ += g.indices.size() / 3;
                ++total_instanced_nodes_;
                if (k.find("tree") == std::string::npos && k.find("sky") == std::string::npos) {
                    collision->addStaticWorldMesh(g, sec.root_is_identity ? nullptr : &sec.root_transform);
                }
            }
        }
    }
    sec.level_bytes[lod_idx]=pack->uncompressedSize();
    sec.lod_loaded[lod_idx] = true;
    return true;
}

void CEngine::setSectorDetail(CitySectorSlot& sec,int next) {
    const int old=sec.active_lod;
    if(old==next)return;
    // SceneMgr appends newly attached scenes after surviving
    // ones. This order affects coplanar surfaces in adjacent sectors.
    const auto idInLevel=size_t(&sec-sectors_.data());
    auto it=std::find(visible_sectors_.begin(),visible_sectors_.end(),idInLevel);
    if(it!=visible_sectors_.end())visible_sectors_.erase(it);
    if(next>=0)visible_sectors_.push_back(idInLevel);
    sec.resident=old;
    sec.active_lod=next;
    if(!sec.location)return;
    const auto id=sec.location->id;
    if(old>=0) {
        EventLocSceneRemove ev;
        ev.sender=sec.location->target.get();
        ev.detail=old;
        ev.scene=sec.scene_keys[old];
        entities_.broadcast(ev);
    }
    if(next<0) {
        auto path=sec.pak_paths[old].stem().string();
        if(path.size()>2)entities_.activateCtx(path.substr(0,path.size()-2));
        entities_.state(id,"start");
        return;
    }
    static const char* state[]={"lodH","lodM","lodL"};
    entities_.activateCtx(sec.pak_paths[next].stem().string());
    entities_.state(id,state[next]);
    EventLocSceneAdd ev;
    ev.sender=sec.location->target.get();
    ev.detail=next;
    ev.scene=sec.scene_keys[next];
    entities_.broadcast(ev);
}

void CEngine::rebuildWorldInstances() {
    render_.clearWorldInstances();
    for(size_t index:visible_sectors_) {
        const auto& sec=sectors_[index];
        if (sec.active_lod >= 0 && sec.active_lod < 3) {
            for (const auto& inst : sec.lod_instances[sec.active_lod]) {
                render_.addWorldInstance(inst.mesh, inst.world_mat, inst.has_identity_mat);
            }
        }
    }
}

void CEngine::updateSectorLODs(const Vec3& cam_pos,float interval,bool initial) {
    bool changed=initial;
    auto switchDetail=[&](CitySectorSlot& sec,int next) {
        changed |= (sec.active_lod!=next);
        setSectorDetail(sec,next);
    };

    for(auto& sec:sectors_) {
        const float distance=sec.has_bound?std::max(0.f,
            sectorDistance(cam_pos,sec.bound_center,sec.bound_half_extents)):0.f;
        const auto choice=level_->detailAt(distance);
        sec.requested=choice.first;
        sec.standby=choice.second;
        if(initial) {
            // The synchronous startup loads both contexts, with the
            // initial reference point at the map origin.
            switchDetail(sec,sec.requested);
            sec.resident=sec.standby;
        } else if(sec.contains(sec.requested)) {
            switchDetail(sec,sec.requested);
        } else if(sec.standby!=CitySectorSlot::empty && sec.resident==sec.standby) {
            switchDetail(sec,sec.standby);
        }
    }

    // Normal reads are throttled to 10 MiB/s of inflated data by the
    // original PAK stream. Use the simulation interval as the time base
    // and publish a completed transfer at a frame boundary.
    constexpr double rate=10.*1024*1024;
    if(!initial) {
        if(transfer_.detail!=CitySectorSlot::empty) {
            auto& sec=sectors_[transfer_.sector];
            const int d=transfer_.detail;
            if(transfer_.bytes>0)transfer_.bytes-=interval*rate;
            // Measured frame delay between the read, resource creation
            // and scene binding. Wall-clock I/O in the 2005 build can
            // complete a frame or two earlier or later.
            else if(transfer_.staging)--transfer_.staging;
            else {
                if(d==sec.requested)switchDetail(sec,d);
                else if(d==sec.standby)sec.resident=d;
                transfer_={};
            }
        } else {
            // A currently visible scene has priority over prefetch.
            for(int pass=0;pass<2 && transfer_.detail==CitySectorSlot::empty;++pass) {
                for(size_t i=0;i<sectors_.size();++i) {
                    auto& sec=sectors_[i];
                    int d=pass==0?sec.requested:sec.standby;
                    if(d==CitySectorSlot::empty || sec.contains(d))continue;
                    if(d>=0 && !sec.lod_loaded[d] && !ensureSectorLodLoaded(sec,d,nullptr))continue;
                    transfer_={i,d,d<0?0.:double(sec.level_bytes[d])};
                    break;
                }
            }
        }
    }

    if (changed) rebuildWorldInstances();
}

void CEngine::activeLodCounts(int& out_h, int& out_m, int& out_l) const {
    out_h = out_m = out_l = 0;
    for (const auto& s : sectors_) {
        if (s.active_lod == 0) ++out_h;
        else if (s.active_lod == 1) ++out_m;
        else if (s.active_lod == 2) ++out_l;
    }
}

void CEngine::emitWheelSkidAndSmoke(float dt) {
    if (!player_car_) return;
    using namespace dynamics;
    render_.ageSkidMarks();

    smoke_emit_accum_ += dt;
    bool emit_puff_now = false;
    if (smoke_emit_accum_ >= 0.024f) {
        smoke_emit_accum_ = 0.0f;
        emit_puff_now = extra_smoke_;
    }

    for (int i = 0; i < 4; ++i) {
        auto& w = player_car_->wheelMut(i);
        if (!w.grounded || !w.in_slip) {
            w.has_prev_skid = false;
            continue;
        }

        if (emit_puff_now) {
            float spd = std::sqrt(player_car_->velocity.x * player_car_->velocity.x +
                                  player_car_->velocity.z * player_car_->velocity.z);
            float intensity = std::clamp(spd / 22.0f, 0.35f, 1.0f);
            smoke_sys_.emitPuff(w.contact_point, player_car_->velocity, intensity);
        }

        const Vec3 offset=w.trace_right*WheelTrace::half_width;
        const Vec3 left=w.contact_point-offset, right=w.contact_point+offset;
        const auto dl=left-w.prev_skid_left,dr=right-w.prev_skid_right;
        // The two edges can have different lengths while steering.
        if (dot(dl,dl)<=.001f && dot(dr,dr)<=.001f) continue;
        const float pressure=std::min(w.normal_load/2500.f,1.f);
        const float opacity=pressure*((std::clamp(std::abs(w.slip_ratio),.2f,1.f)-.2f)/.8f);
        if (w.has_prev_skid) {
            const float stride=length(dl)/WheelTrace::repeat_distance;
            const float v=w.trace_v+stride;
            w.trace_v=v+stride;
            const Vec3 up{0,WheelTrace::lift,0};
            if (w.trace_opacity>0 || opacity>0)
                render_.addSkidSegment(i,{w.prev_skid_left+up,w.prev_skid_right+up,left+up,right+up,
                    w.trace_opacity,opacity,w.trace_v,v});
        }
        w.prev_skid_left=left;
        w.prev_skid_right=right;
        w.trace_opacity=opacity;
        w.has_prev_skid=true;
    }

    // Also emit cornering tire smoke behind TOpponent Brabus rival in fast turns!
    if (emit_puff_now) {
        if (const auto* opp = traffic_mgr_.opponent()) {
            if (opp->active && opp->is_drifting) {
                Vec3 back{opp->position.x - std::sin(opp->yaw) * 1.4f,
                          opp->position.y,
                          opp->position.z - std::cos(opp->yaw) * 1.4f};
                smoke_sys_.emitPuff(back, opp->velocity, 0.75f);
            }
        }
    }
}

void CEngine::resetPlayer(bool road) {
    audio_.reset();
    Vec3 sp = phys_world_->findSpawnPoint();
    float yaw = start_yaw_;
    const bool on_road=(traffic_mgr_.duel || road) &&
        traffic_mgr_.findPlayerSpawnOnRoad(phys_world_.get(), sp, yaw);
    if (have_start_ && !on_road) player_car_->spawnAtLocator(level_start_,yaw,mega_,opening_eye_);
    else player_car_->resetAt(sp,yaw);
    traffic_mgr_.spawnInitialTraffic(player_car_->position, yaw, phys_world_.get());
    smoke_sys_.clear();
    render_.clearSkidMarks();
}

void CEngine::drawPlayer() {
    if (player_car_ && car_chassis_gpu_) {
        render_.renderDynamicMesh(car_chassis_gpu_.get(), player_car_->chassisWorldMatrix(),&player_car_->damage);
        for (int w = 0; w < 4; ++w) {
            for (const auto& wp : car_corner_wheels_gpu_[w]) {
                Mat4 wmat = wp.transform(*player_car_,w);
                render_.renderDynamicMesh(wp.mesh.get(), wmat);
            }
        }
    }
}

// The original presents twice while the controller time is still zero.
// Measure these views offscreen. Neither pass advances traffic, the ODE
// clock, the animation timer or the first controllable camera position.
void CEngine::meterOpening(bool placed) {
    if(!render_.hasDevice())return;
    const auto& car=*player_car_;
    const auto view=car.cameraView(fov_x_);
    render_.setCameraAxes(placed?car.camera.eye:opening_eye_,
        placed?view.forward:Vec3{0,0,1},placed?view.up:Vec3{0,1,0},
        view.fov_x,view.z_near,view.z_far);
    if(!render_.beginFrame(0.f,1.f,true))return;
    if(mega_) {
        if(placed)drawPlayer();
        else render_.renderWorldMeshes();
    }
    // Frunze meters the static world inside beginFrame. MEGA meters
    // the colour target in its first reduction pass after drawing.
    render_.resolveHdrPostProcess(1.f);
    render_.endFrame();
}

void CEngine::tick(float dt, bool window_focused) {
    elapsed_sec_ += static_cast<double>(dt);
    ++frame_count_;

    input_.poll(window_focused);
    const auto& ctrl = input_.controlState();

    if (ctrl.road_start && !mega_) {
        traffic_mgr_.duel = false;
        resetPlayer(true);
    } else if (ctrl.toggle_duel && !mega_) {
        traffic_mgr_.duel = !traffic_mgr_.duel;
        resetPlayer();
    } else if (ctrl.reset_car && player_car_ && phys_world_) {
        traffic_mgr_.duel = false;
        resetPlayer();
    }

    if (phys_world_) phys_world_->step(Car::vehicleInterval(dt));
    if (player_car_) {
        traffic_mgr_.update(dt, player_car_.get(), phys_world_.get());
        player_car_->stepVehicle(dt,ctrl,phys_world_.get(),&traffic_mgr_);
        emitWheelSkidAndSmoke(dt);
        smoke_sys_.update(dt);

        audio_.updateVehicle(*player_car_,dt);

        if (player_car_->position.y < phys_world_->findSpawnPoint().y - 25.0f) resetPlayer();
        if (ctrl.toggle_wireframe) render_.toggleWireframe();
        if (ctrl.toggle_lights) render_.toggleLights();
        if (ctrl.signal_left) render_.indicator(-1.f);
        if (ctrl.signal_right) render_.indicator(1.f);
        const auto& eye=player_car_->camera.eye;
        render_.setPlayerMesh(player_car_->chassisWorldMatrix());
        render_.setPlayer(player_car_->position, player_car_->yaw,
                          player_car_->pedalAxes().brake>.1f,player_car_->hud.gear==0,player_car_->turnLamp());
        const auto view=player_car_->cameraView(fov_x_);
        render_.setCameraAxes(eye,view.forward,view.up,view.fov_x,view.z_near,view.z_far);
        updateSectorLODs(eye,Car::vehicleInterval(dt));
    }

    entities_.updateAll(dt);

    if (render_.beginFrame(static_cast<float>(elapsed_sec_), dt)) {
        if (!mega_ && player_car_ && car_chassis_gpu_ && render_.hasDevice()) {
            const auto body=player_car_->chassisWorldMatrix();
            ShadowBounds bounds(body);
            bounds.includeBox(body,car_chassis_gpu_->bbox_center,car_chassis_gpu_->bbox_extents);
            const auto& model=player_car_->model;
            for (const auto& camera:model.onboard_cameras) {
                const auto* p=camera.transform.m+12;
                bounds.include({p[0]-model.chassis.mesh_offset.x,p[1]-model.chassis.mesh_offset.y,
                                p[2]-model.chassis.mesh_offset.z});
            }
            for (int w=0;w<4;++w) {
                for (const auto& part:car_corner_wheels_gpu_[w])
                    bounds.includeBox(part.transform(*player_car_,w),part.mesh->bbox_center,part.mesh->bbox_extents);
            }
            if (render_.beginCarShadow(bounds.center(),bounds.radius())) {
                render_.addShadowCaster(car_chassis_gpu_.get(),body);
                for(int w=0;w<4;++w)
                    for(const auto& part:car_corner_wheels_gpu_[w])
                        render_.addShadowCaster(part.mesh.get(),part.transform(*player_car_,w));
                render_.endCarShadow();
            }
        }
        render_.renderWorldMeshes();
        render_.renderWater(static_cast<float>(elapsed_sec_));

        drawPlayer();
        traffic_mgr_.render(render_);

        if (player_car_) {
            traffic_mgr_.gatherTrafficLightVisuals(player_car_->camera.eye, lamp_visuals_);
            render_.renderTrafficLights(lamp_visuals_);
        }

        smoke_sys_.buildRenderSprites(smoke_sprites_);
        render_.renderSmokeParticles(smoke_sprites_);

        // Execute 5-octave HDR Bloom / Glow & avgExpose_6 auto-exposure onto backbuffer!
        render_.resolveHdrPostProcess(dt);
        render_.renderSkidMarks();

        if (player_car_) {
            bool has_rival = (traffic_mgr_.opponent() != nullptr && traffic_mgr_.opponent()->active);
            // The gauge follows driveline speed, including wheelspin.
            // Telemetry still reports the chassis velocity over the ground.
            const float indicated=std::abs(.3f*player_car_->model.driveline.shaft);
            render_.renderCarHUD(indicated,
                                 player_car_->hud.rpm,
                                 player_car_->hud.gear,
                                 player_car_->hud.gearLabel(),
                                 has_rival ? traffic_mgr_.playerRacePosition() : 0,
                                 has_rival ? 2 : 0,
                                 traffic_mgr_.opponentGapMeters());
        }
        render_.endFrame();
    }
}

void CEngine::shutdown() {
    if(player_car_)player_car_->events=nullptr;
    entities_.clear();
    scenes_.terminate();
    level_=nullptr;
    trace_=nullptr;
    player_car_=nullptr;
    phys_world_=nullptr;
    smoke_sys_.clear();
    traffic_mgr_.clear();
    sectors_.clear();
    visible_sectors_.clear();
    for (auto& cw : car_corner_wheels_gpu_) cw.clear();
    car_chassis_gpu_ = Ptr<GpuMesh>{};
    packs_.clear();
    lamp_visuals_.clear();
    smoke_sprites_.clear();
    smoke_emit_accum_=0;
    audio_.shutdown();
    render_.shutdown();
}

} // namespace artyshock
