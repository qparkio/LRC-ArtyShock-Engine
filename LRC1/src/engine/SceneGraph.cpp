#include "SceneGraph.hpp"
#include "../car/BodyDamage.hpp"
#include "AudioDSound.hpp"
#include "../core/TypeRegistry.hpp"
#include <unordered_map>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <fstream>

namespace artyshock {
namespace {

uint32_t rd_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

int32_t rd_i32(const uint8_t* p) {
    return static_cast<int32_t>(rd_u32(p));
}

float rd_f32(const uint8_t* p) {
    uint32_t u = rd_u32(p);
    float f = 0.0f;
    std::memcpy(&f, &u, 4);
    return f;
}

std::string to_lower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

bool readShortStr(const uint8_t* buf, size_t len, size_t& pos, std::string& out) {
    if (pos >= len) return false;
    uint8_t slen = buf[pos++];
    if (pos + slen > len) return false;
    out.assign(reinterpret_cast<const char*>(buf + pos), slen);
    pos += slen;
    return true;
}

bool parseNodeBodyRecursive(const uint8_t* buf, size_t end_pos, size_t& pos,
                            const std::string& cls_name, const std::string& node_name,
                            StateSceneNode& out, int depth, bool extra_tag) {
    if (depth > 32 || pos + 52 > end_pos) return false;
    out = StateSceneNode{};
    out.class_name = cls_name;
    out.name = node_name;

    float f12[12]{};
    for (int i = 0; i < 12; ++i) f12[i] = rd_f32(buf + pos + i * 4);
    pos += 48;

    out.local_matrix = Mat4{};
    out.local_matrix.m[0]  = f12[0];  out.local_matrix.m[1]  = f12[1];  out.local_matrix.m[2]  = f12[2];  out.local_matrix.m[3]  = 0.0f;
    out.local_matrix.m[4]  = f12[3];  out.local_matrix.m[5]  = f12[4];  out.local_matrix.m[6]  = f12[5];  out.local_matrix.m[7]  = 0.0f;
    out.local_matrix.m[8]  = f12[6];  out.local_matrix.m[9]  = f12[7];  out.local_matrix.m[10] = f12[8];  out.local_matrix.m[11] = 0.0f;
    out.local_matrix.m[12] = f12[9];  out.local_matrix.m[13] = f12[10]; out.local_matrix.m[14] = f12[11]; out.local_matrix.m[15] = 1.0f;

    out.flags = rd_u32(buf + pos);
    pos += 4;

    if (!readShortStr(buf, end_pos, pos, out.tag1)) return false;
    if (!readShortStr(buf, end_pos, pos, out.tag2)) return false;
    if (extra_tag) {
        if (!readShortStr(buf, end_pos, pos, out.tag3)) return false;
    }
    if (pos + 4 > end_pos) return false;
    uint32_t nchild = rd_u32(buf + pos);
    pos += 4;

    if (cls_name == "Mesh") {
        if (!readShortStr(buf, end_pos, pos, out.mesh_scene_path)) return false;
        if (!readShortStr(buf, end_pos, pos, out.mesh_vrtdiff_key)) return false;
        if (pos + 4 > end_pos) return false;
        out.mesh_flags = rd_u32(buf + pos);
        pos += 4;
    } else if (cls_name == "Light") {
        // June's point lights carry a type tag and attenuation/cone fields.
        if (pos + 44 <= end_pos && rd_u32(buf + pos) <= 3) {
            out.light_type = rd_u32(buf+pos);
            out.light_rgb = {rd_f32(buf+pos+4),rd_f32(buf+pos+8),rd_f32(buf+pos+12)};
            out.light_intensity=rd_f32(buf+pos+20);
            out.light_attenuation={rd_f32(buf+pos+24),rd_f32(buf+pos+28),rd_f32(buf+pos+32)};
            out.inner_cone=rd_f32(buf+pos+36);
            out.outer_cone=rd_f32(buf+pos+40);
            pos += 44;
        } else {
        if (pos + 12 > end_pos) return false;
        out.light_rgb = {rd_f32(buf + pos), rd_f32(buf + pos + 4), rd_f32(buf + pos + 8)};
        pos += 12;
        }
    } else if (cls_name == "Camera") {
        if (pos + 16 > end_pos) return false;
        out.cam_fov_x = rd_f32(buf + pos + 0);
        out.cam_fov_y = rd_f32(buf + pos + 4);
        out.cam_near  = rd_f32(buf + pos + 8);
        out.cam_far   = rd_f32(buf + pos + 12);
        pos += 16;
    }

    if (nchild > 4096) return false;
    out.children.resize(nchild);
    for (uint32_t c = 0; c < nchild; ++c) {
        std::string c_cls, c_name;
        if (!readShortStr(buf, end_pos, pos, c_cls)) return false;
        if (!readShortStr(buf, end_pos, pos, c_name)) return false;
        if (!parseNodeBodyRecursive(buf, end_pos, pos, c_cls, c_name, out.children[c], depth + 1, extra_tag))
            return false;
    }
    return true;
}

} // namespace

Mat4 multiplyMat4(const Mat4& a, const Mat4& b) {
    Mat4 r{};
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            r.m[row * 4 + col] =
                a.m[row * 4 + 0] * b.m[0 * 4 + col] +
                a.m[row * 4 + 1] * b.m[1 * 4 + col] +
                a.m[row * 4 + 2] * b.m[2 * 4 + col] +
                a.m[row * 4 + 3] * b.m[3 * 4 + col];
        }
    }
    return r;
}

void SoundNode::play(AudioDSound& audio) const {
    if(!bank.empty())audio.playOneShot(bank,std::clamp(volume,0.f,1.f));
}

Ptr<TransformNode> SceneMgr::initialize(const StateSceneNode& record,const Mat4& parent) {
    auto root=TypeRegistry::instance().create<TransformNode>(record.class_name);
    if(!root)return {};
    const auto first=nodes.size();
    root->name=record.name;
    root->local_matrix=record.local_matrix;
    root->world_matrix=multiplyMat4(record.local_matrix,parent);
    root->flags=record.flags;
    root->tag1=record.tag1;
    root->tag2=record.tag2;
    root->tag3=record.tag3;
    if(auto* camera=dynamic_cast<CameraNode*>(root.get())) {
        camera->fov_x=record.cam_fov_x;
        camera->fov_y=record.cam_fov_y;
        camera->fov_deg=record.cam_fov_x*57.2957795f;
        camera->near_plane=record.cam_near;
        camera->far_plane=record.cam_far;
    } else if(auto* mesh=dynamic_cast<MeshNode*>(root.get())) {
        mesh->scene_path=record.mesh_scene_path;
        mesh->vertex_light_key=record.mesh_vrtdiff_key;
        mesh->mesh_flags=record.mesh_flags;
    } else if(auto* light=dynamic_cast<LightNode*>(root.get())) {
        light->color=record.light_rgb;
        light->intensity=record.light_intensity;
        light->attenuation=record.light_attenuation;
        light->type=record.light_type;
        if(auto* spot=dynamic_cast<LightSpotNode*>(light)) {
            spot->inner_cone=record.inner_cone;
            spot->outer_cone=record.outer_cone;
        }
    }
    nodes.push_back(root);
    for(const auto& item:record.children) {
        auto child=initialize(item,root->world_matrix);
        if(!child) {
            nodes.resize(first);
            return {};
        }
        root->children.push_back(child);
    }
    return root;
}

void GeoMeshData::selectGarageBody(BodyDamage& damage,Vec3 offset) {
    // All tuning sets occupy the same space. The parking demo fits stock
    // parts and updates only the damage mesh, leaving the buffers intact.
    batches.erase(std::remove_if(batches.begin(),batches.end(),[](const auto& b) {
        return b.part.rfind("t1_",0)==0 || b.part.rfind("t2_",0)==0;
    }),batches.end());
    damage.parts.clear();
    std::unordered_map<std::string,int> slots;
    for(const auto& b:batches) {
        if(b.variant!="dmg_0")continue;
        if(!slots.emplace(b.part,int(damage.parts.size())).second)continue;
        const auto c=b.sphere_center;
        damage.parts.push_back({b.part,{c.x+offset.x,c.y+offset.y,c.z+offset.z},b.sphere_radius});
    }
    // Some meshes precede their Dmg_0 in the file.
    for(auto& b:batches) {
        if(b.variant!="dmg_0" && b.variant!="dmg_1" && b.variant!="dmg_2")continue;
        auto found=slots.find(b.part);
        if(found==slots.end())continue;
        b.damage_slot=found->second;
        b.damage_mesh=b.variant.back()-'0';
        auto& p=damage.parts[b.damage_slot];
        p.last_mesh=std::max(p.last_mesh,b.damage_mesh);
    }
}

GeoBsp::Node GeoBsp::node(uint32_t index) const {
    const auto* p=data_.data()+20*size_t(index);
    const uint32_t flags=rd_u32(p+12);
    const float a=rd_f32(p), b=rd_f32(p+4);
    const float c=(flags & 0x400000u) ? -1.f : 1.f;
    const uint32_t axis=flags>>30;
    Vec3 normal=axis==0 ? Vec3{c,a,b} : (axis==1 ? Vec3{a,c,b} : Vec3{a,b,c});
    const uint32_t base=flags & 0x3fffffu;
    const uint32_t stride=(flags>>28)&3;
    return {normal,rd_f32(p+8),(flags&0x800000u)?base:0,
            stride?base+stride:0,(flags>>24)&15,p+16};
}

std::shared_ptr<const GeoBsp> GeoBsp::read(const uint8_t* p,size_t size,uint32_t triangles) {
    if (size<4) return {};
    const uint32_t count=rd_u32(p);
    if (!count || count>(size-4)/20 || count>0x400000u || !triangles) return {};
    auto tree=std::make_shared<GeoBsp>();
    tree->triangles_=triangles;
    tree->data_.assign(p+4,p+4+20*size_t(count));
    // Check bounds and uniqueness of child links before accepting the tree.
    // The extra byte on a node pads the final three-byte face reference.
    std::vector<uint8_t> referenced(count);
    referenced[0]=1;
    for(uint32_t i=0;i<count;) {
        const Node n=tree->node(i);
        const uint32_t slots=(17+n.count*3+19)/20;
        if(!referenced[i] || slots>count-i || !std::isfinite(n.distance) ||
           !std::isfinite(n.normal.x+n.normal.y+n.normal.z)) return {};
        for(uint32_t j=1;j<slots;++j) if(referenced[i+j]) return {};
        for(auto child : {n.negative,n.positive}) if(child) {
            if(child<i+slots || child>=count || referenced[child]) return {};
            referenced[child]=1;
        }
        for(uint32_t j=0;j<n.count;++j) if(n.triangle(j)>=triangles) return {};
        i+=slots;
    }
    return tree;
}

bool GeoMeshData::parse212(const std::string& mesh_name,
                           const uint8_t* buf, size_t len,
                           GeoMeshData& out) {
    if (!buf || len < 72) return false;
    if (std::memcmp(buf + 0x38, "21.2", 4) != 0) return false;

    out = GeoMeshData{};
    out.name = mesh_name;

    uint32_t n_str = rd_u32(buf + 0x00);
    uint32_t n_mat = rd_u32(buf + 0x04);
    uint32_t n_obj = rd_u32(buf + 0x08);
    uint32_t n_sub = rd_u32(buf + 0x0C);
    uint32_t n_tri = rd_u32(buf + 0x10);
    uint32_t n_vrt = rd_u32(buf + 0x14);
    uint32_t n_vb  = rd_u32(buf + 0x18);

    out.bbox_center  = {rd_f32(buf + 0x1C), rd_f32(buf + 0x20), rd_f32(buf + 0x24)};
    out.bbox_extents = {rd_f32(buf + 0x28), rd_f32(buf + 0x2C), rd_f32(buf + 0x30)};
    out.bbox_radius  = rd_f32(buf + 0x34);
    uint32_t str_sz  = rd_u32(buf + 0x44);

    size_t pos = 72;
    if (pos + str_sz + size_t(n_str) * 4 > len) return false;
    const uint8_t* sblob = buf + pos;
    pos += str_sz;
    const uint8_t* soffs = buf + pos;
    pos += size_t(n_str) * 4;

    auto get_str = [&](uint32_t idx) -> std::string {
        if (idx >= n_str) return "";
        uint32_t off = rd_u32(soffs + idx * 4);
        if (off >= str_sz) return "";
        const char* start = reinterpret_cast<const char*>(sblob + off);
        size_t max_l = str_sz - off;
        size_t l = 0;
        while (l < max_l && start[l] != '\0') ++l;
        return std::string(start, l);
    };

    size_t mats_bytes = size_t(n_mat) * 12;
    size_t objs_bytes = size_t(n_obj) * 220;
    size_t subs_bytes = size_t(n_sub) * 60;
    size_t tris_bytes = size_t(n_tri) * 9;
    size_t vbs_bytes  = size_t(n_vb)  * 28;
    size_t pos_bytes  = size_t(n_vrt) * 12;

    if (pos + mats_bytes + objs_bytes + subs_bytes + tris_bytes + vbs_bytes + pos_bytes > len)
        return false;

    const uint8_t* mats_ptr = buf + pos; pos += mats_bytes;
    const uint8_t* objs_ptr = buf + pos; pos += objs_bytes;
    const uint8_t* subs_ptr = buf + pos; pos += subs_bytes;
    const uint8_t* tris_ptr = buf + pos; pos += tris_bytes;
    const uint8_t* vbs_ptr  = buf + pos; pos += vbs_bytes;
    const uint8_t* vrts_ptr = buf + pos; pos += pos_bytes;

    bool scene_is_skybox = false;
    bool scene_is_water = false;
    std::string default_envmap;
    for (uint32_t si = 0; si < n_str; ++si) {
        std::string s = get_str(si);
        if (s == "skyBox") scene_is_skybox = true;
        else if (s == "water") scene_is_water = true;
    }
    for (uint32_t mi = 0; mi < n_mat; ++mi) {
        uint32_t s_idx = rd_u32(mats_ptr + mi * 12 + 0);
        uint32_t role  = rd_u32(mats_ptr + mi * 12 + 8);
        if (role == 7 || role == 8) {
            default_envmap = get_str(s_idx);
        }
    }

    out.vertices.resize(n_vrt);
    for (uint32_t v = 0; v < n_vrt; ++v) {
        out.vertices[v].x = rd_f32(vrts_ptr + v * 12 + 0);
        out.vertices[v].y = rd_f32(vrts_ptr + v * 12 + 4);
        out.vertices[v].z = rd_f32(vrts_ptr + v * 12 + 8);
    }

    for (uint32_t vb = 0; vb < n_vb; ++vb) {
        const uint8_t* vd = vbs_ptr + vb * 28;
        uint32_t vb_cnt    = rd_u32(vd + 4);
        uint32_t vb_stride = rd_u32(vd + 8);
        uint32_t vb_bytes  = rd_u32(vd + 12);
        uint32_t vb_start  = rd_u32(vd + 16);
        if (pos + vb_bytes > len) break;
        const uint8_t* extra = buf + pos;
        pos += vb_bytes;

        if (vb_stride >= 12) {
            for (uint32_t i = 0; i < vb_cnt && (vb_start + i) < n_vrt; ++i) {
                if ((i + 1) * vb_stride > vb_bytes) break;
                const uint8_t* ev = extra + i * vb_stride;
                GeoVertex& gv = out.vertices[vb_start + i];
                gv.nx = rd_f32(ev + 0);
                gv.ny = rd_f32(ev + 4);
                gv.nz = rd_f32(ev + 8);
                if (vb_stride >= 20) {
                    gv.u0 = rd_f32(ev + 12);
                    gv.v0 = rd_f32(ev + 16);
                    gv.u1 = gv.u0; gv.v1 = gv.v0;
                    gv.u2 = gv.u0; gv.v2 = gv.v0;
                }
                if ((rd_u32(vd)&0x4000u) && vb_stride>=36) {
                    // Water has one UV pair and a signed tangent, not three UV pairs.
                    gv.tx=rd_f32(ev+20);gv.ty=rd_f32(ev+24);
                    gv.tz=rd_f32(ev+28);gv.tw=rd_f32(ev+32);
                    continue;
                }
                if (vb_stride >= 28) {
                    gv.u1 = rd_f32(ev + 20);
                    gv.v1 = rd_f32(ev + 24);
                    gv.u2 = gv.u1; gv.v2 = gv.v1;
                }
                if (vb_stride >= 36) {
                    gv.u2 = rd_f32(ev + 28);
                    gv.v2 = rd_f32(ev + 32);
                }
            }
        }
    }

    out.bsp=GeoBsp::read(buf+pos,len-pos,n_tri);

    auto mat_info = [&](int32_t mat_idx, uint32_t& out_role) -> std::string {
        out_role = 0;
        if (mat_idx < 0 || static_cast<uint32_t>(mat_idx) >= n_mat) return "";
        const uint8_t* mp = mats_ptr + static_cast<size_t>(mat_idx) * 12;
        out_role = rd_u32(mp + 8);
        return get_str(rd_u32(mp + 0));
    };

    out.indices.reserve(size_t(n_tri) * 3);
    out.batches.reserve(n_sub);

    for (uint32_t s = 0; s < n_sub; ++s) {
        const uint8_t* sp = subs_ptr + s * 60;
        uint32_t obj_idx   = rd_u32(sp + 20);
        uint32_t tri_count = rd_u32(sp + 32);
        uint32_t tri_start = rd_u32(sp + 36);
        if (tri_count == 0 || tri_start > n_tri || tri_count > n_tri - tri_start) continue;

        GeoSubmeshBatch batch;
        batch.sphere_center={rd_f32(sp+4),rd_f32(sp+8),rd_f32(sp+12)};
        batch.sphere_radius=rd_f32(sp+16);
        if(!std::isfinite(batch.sphere_radius))batch.sphere_radius=0;
        batch.cull_back_faces=(rd_u32(sp)&0x10u)!=0;
        batch.part = to_lower(get_str(rd_u32(sp+24)));
        batch.variant = to_lower(get_str(rd_u32(sp+28)));
        batch.index_start = static_cast<uint32_t>(out.indices.size());
        batch.tri_count = tri_count;
        batch.source_triangle = tri_start;
        batch.is_skybox = scene_is_skybox;
        batch.is_water = scene_is_water;

        if (obj_idx < n_obj) {
            const uint8_t* op = objs_ptr + size_t(obj_idx) * 220;
            uint32_t obj_flags = rd_u32(op + 0x00);
            // The object record carries independent diffuse, specular and
            // normal-incidence reflection coefficients. The car shaders use
            // the stored emissive intensity directly, with no diffuse factor.
            batch.diffuse_color={rd_f32(op+4),rd_f32(op+8),rd_f32(op+12)};
            batch.bump_scale=std::max(1.e-4f,rd_f32(op+0x4c));
            batch.diffuse=std::max(0.f,rd_f32(op+0x10));
            batch.spec_color={rd_f32(op+0x14),rd_f32(op+0x18),rd_f32(op+0x1c)};
            batch.specular=std::max(0.f,rd_f32(op+0x20));
            batch.reflectivity=std::clamp(rd_f32(op+0x28),0.f,1.f);
            batch.emit_color={rd_f32(op+0x38),rd_f32(op+0x3c),rd_f32(op+0x40)};
            batch.emission=std::max(0.f,rd_f32(op+0x44));
            batch.reflect=(obj_flags&0x20u)!=0;
            batch.alpha_gloss=(obj_flags&6u)==6u;
            batch.alpha_opacity=(obj_flags&6u)==2u;
            batch.opacity      = std::clamp(rd_f32(op + 0x2C), 0.f, 1.0f);

            const int slot_offs[4] = {0x50, 0x60, 0x70, 0x80};
            const int uv_offs[4]   = {0x5C, 0x6C, 0x7C, 0x8C};
            for (int sl = 0; sl < 4; ++sl) {
                int32_t midx = rd_i32(op + slot_offs[sl]);
                if (midx < 0) continue;
                uint32_t role = 0;
                std::string mname = mat_info(midx, role);
                if (mname.empty()) continue;
                int32_t uv_idx = rd_i32(op + uv_offs[sl]);
                if (role == 3) {
                    batch.lightmap_name = mname;
                    // The atlas shader reads the last UV pair from the stream.
                    // A few exported buildings carry the base channel in both
                    // material slots even though the GEO supplies a second pair.
                    const uint32_t stream = rd_u32(sp+40);
                    if (stream < n_vb) {
                        const uint32_t format=rd_u32(vbs_ptr+size_t(stream)*28);
                        const uint32_t channels=(format>>11)&7u;
                        if (channels>=2 && channels<=3) uv_idx=int32_t(channels-1);
                    }
                    batch.lightmap_uv_set = static_cast<uint8_t>(std::clamp(uv_idx, 0, 2));
                } else if (role == 2) {
                    batch.detail_name = mname;
                    batch.detail_uv_set = static_cast<uint8_t>(std::clamp(uv_idx,0,2));
                } else if (role == 7 || role == 8) {
                    batch.envmap_name = mname;
                } else if (batch.texture_name.empty()) {
                    batch.texture_name = mname;
                }
            }

            if ((obj_flags & 0x20u) != 0 && batch.envmap_name.empty() && !default_envmap.empty()) {
                batch.envmap_name = default_envmap;
            }
            if (batch.is_skybox && batch.envmap_name.empty()) {
                batch.envmap_name = default_envmap.empty() ? "envMap" : default_envmap;
            }
            if (batch.is_water) {
                if (batch.texture_name.empty()) batch.texture_name = "waves1";
                if (batch.envmap_name.empty()) batch.envmap_name = "envMap";
            }
            batch.alpha_mask=(obj_flags&6u)==4u;
            batch.alpha_blend=!batch.is_water && (batch.opacity<1.f || batch.alpha_opacity);
        }

        for (uint32_t t = 0; t < tri_count; ++t) {
            const uint8_t* tp = tris_ptr + size_t(tri_start + t) * 9;
            uint32_t i0 = uint32_t(tp[0]) | (uint32_t(tp[1]) << 8) | (uint32_t(tp[2]) << 16);
            uint32_t i1 = uint32_t(tp[3]) | (uint32_t(tp[4]) << 8) | (uint32_t(tp[5]) << 16);
            uint32_t i2 = uint32_t(tp[6]) | (uint32_t(tp[7]) << 8) | (uint32_t(tp[8]) << 16);
            if (i0 < n_vrt && i1 < n_vrt && i2 < n_vrt) {
                out.indices.push_back(i0);
                out.indices.push_back(i1);
                out.indices.push_back(i2);
            } else {
                out.indices.push_back(0);
                out.indices.push_back(0);
                out.indices.push_back(0);
            }
        }
        out.batches.push_back(std::move(batch));
    }

    // The exported tangent space must be preserved for animated waves.
    if (!scene_is_water) for (size_t t = 0; t + 2 < out.indices.size(); t += 3) {
        GeoVertex& v0 = out.vertices[out.indices[t + 0]];
        GeoVertex& v1 = out.vertices[out.indices[t + 1]];
        GeoVertex& v2 = out.vertices[out.indices[t + 2]];

        float dx1 = v1.x - v0.x, dy1 = v1.y - v0.y, dz1 = v1.z - v0.z;
        float dx2 = v2.x - v0.x, dy2 = v2.y - v0.y, dz2 = v2.z - v0.z;
        float du1 = v1.u0 - v0.u0, dv1 = v1.v0 - v0.v0;
        float du2 = v2.u0 - v0.u0, dv2 = v2.v0 - v0.v0;
        float det = du1 * dv2 - du2 * dv1;
        if (std::abs(det) > 1e-6f) {
            float inv = 1.0f / det;
            Vec3 tan{
                (dx1 * dv2 - dx2 * dv1) * inv,
                (dy1 * dv2 - dy2 * dv1) * inv,
                (dz1 * dv2 - dz2 * dv1) * inv
            };
            float tl = std::sqrt(tan.x * tan.x + tan.y * tan.y + tan.z * tan.z);
            if (tl > 1e-5f) {
                tan.x /= tl; tan.y /= tl; tan.z /= tl;
                v0.tx = v1.tx = v2.tx = tan.x;
                v0.ty = v1.ty = v2.ty = tan.y;
                v0.tz = v1.tz = v2.tz = tan.z;
                v0.tw = v1.tw = v2.tw = 1.0f;
            }
        }
    }

    return !out.vertices.empty() && !out.indices.empty();
}

bool parseEntityBinSlices(const std::vector<uint8_t>& entity_bin,
                          std::vector<EntityStateSlice>& out_slices) {
    out_slices.clear();
    if (entity_bin.size() < 4) return false;
    const uint8_t* buf = entity_bin.data();
    size_t len = entity_bin.size();
    size_t pos = 0;

    uint32_t count = rd_u32(buf + pos);
    pos += 4;
    if (count > 4096) return false;

    for (uint32_t i = 0; i < count; ++i) {
        EntityStateSlice sl;
        if (!readShortStr(buf, len, pos, sl.name)) return false;
        if (pos + 4 > len) return false;
        uint32_t n_deps = rd_u32(buf + pos);
        pos += 4;
        if (pos + size_t(n_deps) * 4 + 4 > len) return false;
        pos += size_t(n_deps) * 4;

        uint32_t n_states = rd_u32(buf + pos);
        pos += 4;
        if (n_states == 0 || pos + size_t(n_states) * 8 > len) return false;
        for (uint32_t s = 0; s < n_states; ++s) {
            uint32_t sid  = rd_u32(buf + pos);
            uint32_t soff = rd_u32(buf + pos + 4);
            pos += 8;
            if (s + 1 == n_states && (sid & 0x10000000u) != 0) {
                sl.end_offset = soff;
            } else {
                sl.state_offsets.emplace_back(sid, soff);
            }
        }
        out_slices.push_back(std::move(sl));
    }
    return true;
}

bool parseStateSceneTree(const std::vector<uint8_t>& states_bin,
                         const EntityStateSlice& slice,
                         StateSceneNode& out_root) {
    if (slice.state_offsets.empty() || slice.end_offset > states_bin.size()) return false;
    const uint8_t* buf = states_bin.data();

    std::vector<size_t> candidate_starts;
    for (const auto& [sid, soff] : slice.state_offsets) {
        if (sid == 3 && soff + 56 < slice.end_offset) candidate_starts.push_back(soff);
    }
    for (const auto& [sid, soff] : slice.state_offsets) {
        if (sid == 2 && soff + 56 < slice.end_offset) candidate_starts.push_back(soff);
    }

    // The June demo has an additional length-prefixed tag on every scene node.
    for (size_t start_off : candidate_starts) for (bool extra_tag : {false,true}) {
        size_t pos = start_off;
        std::string root_name;
        if (!readShortStr(buf, slice.end_offset, pos, root_name)) continue;
        StateSceneNode candidate;
        if (parseNodeBodyRecursive(buf, slice.end_offset, pos, "Transform", root_name, candidate, 0, extra_tag)) {
            if (pos <= slice.end_offset && (slice.end_offset - pos) <= 4) {
                out_root = std::move(candidate);
                return true;
            }
        }
    }
    return false;
}

bool GeoMeshData::exportWavefrontOBJ(const std::filesystem::path& obj_path) const {
    std::error_code ec;
    std::filesystem::create_directories(obj_path.parent_path(), ec);
    std::ofstream ofs(obj_path);
    if (!ofs) return false;

    ofs << "# ArtyShock 21.2 Mesh Export: " << name << "\n";
    for (const auto& v : vertices) ofs << "v " << v.x << " " << v.y << " " << v.z << "\n";
    for (const auto& v : vertices) ofs << "vn " << v.nx << " " << v.ny << " " << v.nz << "\n";
    for (const auto& v : vertices) ofs << "vt " << v.u0 << " " << (1.0f - v.v0) << "\n";
    for (size_t b = 0; b < batches.size(); ++b) {
        const auto& bat = batches[b];
        ofs << "g batch_" << b << "_" << (bat.texture_name.empty() ? "untextured" : bat.texture_name) << "\n";
        if (!bat.texture_name.empty()) ofs << "usemtl " << bat.texture_name << "\n";
        for (uint32_t t = 0; t < bat.tri_count; ++t) {
            uint32_t i0 = indices[bat.index_start + t * 3 + 0] + 1;
            uint32_t i1 = indices[bat.index_start + t * 3 + 1] + 1;
            uint32_t i2 = indices[bat.index_start + t * 3 + 2] + 1;
            ofs << "f " << i0 << "/" << i0 << "/" << i0 << " "
                        << i1 << "/" << i1 << "/" << i1 << " "
                        << i2 << "/" << i2 << "/" << i2 << "\n";
        }
    }
    return true;
}

} // namespace artyshock
