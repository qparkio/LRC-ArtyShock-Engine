#include "PhysWorld.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>

namespace artyshock {

bool Material::load(const std::vector<uint8_t>& data,size_t start,size_t end) {
    if(start>end || end>data.size() || end-start<13)return false;
    size_t pos=start;
    auto word=[&]() {
        uint32_t v=0;
        for(int i=0;i<4;i++)v|=uint32_t(data[pos++])<<(8*i);
        return v;
    };
    const auto nodes=word(),values=word();
    const auto len=data[pos++];
    if(!nodes || size_t(len)+4>end-pos)return false;
    const std::string root(reinterpret_cast<const char*>(data.data()+pos),len);
    pos+=len;
    const auto count=word();
    ParsedParamBranch params;
    if(root!="params" || !(count&0x10000000u) ||
       !parseParamBranchBody(data.data(),end,pos,root,count,params,0) || pos!=end)return false;
    auto sound=[](const ParsedParamBranch& node) {
        auto it=node.attrs.find("sound");
        if(it==node.attrs.end() || it->second.empty())return std::string{};
        return it->second.back().str_val;
    };
    if(const auto* tyre=params.child("carTire")) {
        friction=tyre->getFloat("friction",friction);
        restitution=tyre->getFloat("bounce",restitution);
        slip_threshold=tyre->getFloat("slip",slip_threshold);
        tyre_sound=sound(*tyre);
    }
    if(const auto* body=params.child("carBody")) {
        body_friction=body->getFloat("friction",body_friction);
        body_bounce=body->getFloat("bounce",body_bounce);
        body_sound=sound(*body);
    }
    return values<=end-start && std::isfinite(friction) && friction>=0 &&
           std::isfinite(slip_threshold) && slip_threshold>=0;
}

bool MaterialDB::load(const std::vector<uint8_t>& bytes,const EntityStateSlice& list,
                      const EntityStateSlice& data,const EntityTemplateHeader& definitions) {
    if(list.state_offsets.empty() || list.end_offset>bytes.size() || data.end_offset>bytes.size())return false;
    size_t pos=list.state_offsets.front().second;
    if(pos+4>list.end_offset)return false;
    uint32_t n=0;
    for(int i=0;i<4;++i)n|=uint32_t(bytes[pos++])<<(8*i);
    if(!n || n>data.state_offsets.size())return false;
    decltype(materials) next;
    for(uint32_t i=0;i<n;++i) {
        if(pos>=list.end_offset)return false;
        const size_t len=bytes[pos++];
        if(pos+len>list.end_offset)return false;
        std::string key(reinterpret_cast<const char*>(bytes.data()+pos),len);
        pos+=len;
        const auto* state=definitions.findState(key);
        if(!state || state->last>=definitions.records.size())return false;
        // A state may select a different numbered record than its index
        // in the template. Use the actual state ID in the context file.
        const auto id=definitions.records[state->last].second;
        auto it=std::find_if(data.state_offsets.begin(),data.state_offsets.end(),
                            [id](auto entry){return entry.first==id;});
        if(it==data.state_offsets.end())return false;
        auto end=std::next(it);
        Ptr<Material> mat(new Material);
        mat->name=key;
        if(!mat->load(bytes,it->second,end==data.state_offsets.end()?data.end_offset:end->second) ||
           !next.emplace(key,mat).second)return false;
    }
    if(pos!=list.end_offset)return false;
    materials=std::move(next);
    return true;
}

namespace {

Vec3 transformPoint(const Vec3& p, const Mat4& m) {
    return {
        p.x * m.m[0] + p.y * m.m[4] + p.z * m.m[8]  + m.m[12],
        p.x * m.m[1] + p.y * m.m[5] + p.z * m.m[9]  + m.m[13],
        p.x * m.m[2] + p.y * m.m[6] + p.z * m.m[10] + m.m[14]
    };
}

/// Christer Ericson's exact closest-point-on-triangle in 3D.
Vec3 closestPointOnTriangle(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
    Vec3 ab{b.x - a.x, b.y - a.y, b.z - a.z};
    Vec3 ac{c.x - a.x, c.y - a.y, c.z - a.z};
    Vec3 ap{p.x - a.x, p.y - a.y, p.z - a.z};

    float d1 = ab.x * ap.x + ab.y * ap.y + ab.z * ap.z;
    float d2 = ac.x * ap.x + ac.y * ap.y + ac.z * ap.z;
    if (d1 <= 0.0f && d2 <= 0.0f) return a;

    Vec3 bp{p.x - b.x, p.y - b.y, p.z - b.z};
    float d3 = ab.x * bp.x + ab.y * bp.y + ab.z * bp.z;
    float d4 = ac.x * bp.x + ac.y * bp.y + ac.z * bp.z;
    if (d3 >= 0.0f && d4 <= d3) return b;

    float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        float v = d1 / std::max(1e-6f, d1 - d3);
        return {a.x + v * ab.x, a.y + v * ab.y, a.z + v * ab.z};
    }

    Vec3 cp{p.x - c.x, p.y - c.y, p.z - c.z};
    float d5 = ab.x * cp.x + ab.y * cp.y + ab.z * cp.z;
    float d6 = ac.x * cp.x + ac.y * cp.y + ac.z * cp.z;
    if (d6 >= 0.0f && d5 <= d6) return c;

    float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        float w = d2 / std::max(1e-6f, d2 - d6);
        return {a.x + w * ac.x, a.y + w * ac.y, a.z + w * ac.z};
    }

    float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        float w = (d4 - d3) / std::max(1e-6f, (d4 - d3) + (d5 - d6));
        return {b.x + w * (c.x - b.x), b.y + w * (c.y - b.y), b.z + w * (c.z - b.z)};
    }

    float denom = 1.0f / std::max(1e-6f, va + vb + vc);
    float v = vb * denom;
    float w = vc * denom;
    return {a.x + ab.x * v + ac.x * w, a.y + ab.y * v + ac.y * w, a.z + ab.z * v + ac.z * w};
}

} // namespace

void PhysWorld::step(float dt) {
    const float clamped = (dt>0.f && dt<1.f) ? dt : 0.f;
    accumulator_ += clamped;
    while (accumulator_ >= fixed_step_) {
        sim_time_ += fixed_step_;
        accumulator_ -= fixed_step_;
    }
}

void PhysWorld::clearStaticGeometry() {
    tris_.clear();
    opening_.reset();
    sections_.assign(1,Section{});
    tree_count_=0;
    road_grid_.clear();
    wall_grid_.clear();
    road_tri_count_ = 0;
    wall_tri_count_ = 0;
    has_spawn_ = false;
    default_spawn_ = {540.0f, 13.0f, 1140.0f};
}

void PhysWorld::addStaticWorldMesh(const GeoMeshData& mesh, const Mat4* world_transform) {
    // Keep the vertex and translation terms separate until the
    // transform into the contact frame. This preserves precision in
    // large scenes and the original order of the matrix composition.
    Vec3 origin{};
    uint32_t space=0;
    Mat4 basis;
    if (world_transform) {
        basis=*world_transform;
        origin={basis.m[12],basis.m[13],basis.m[14]};
        basis.m[12]=basis.m[13]=basis.m[14]=0;
    }
    bool aligned=true;
    for (int i=0;i<12;++i)
        if (basis.m[i]!=(i%5==0?1.f:0.f)) aligned=false;
    if (world_transform || mesh.bsp) {
        space=static_cast<uint32_t>(sections_.size());
        auto& section=sections_.emplace_back();
        section.origin=origin;
        if (mesh.bsp && aligned) {
            section.bsp=mesh.bsp;
            section.faces.resize(mesh.bsp->triangleCount(),UINT32_MAX);
            ++tree_count_;
        }
    }
    auto& section=sections_[space];
    for (const auto& bat : mesh.batches) {
        if (bat.is_skybox || bat.is_water) continue;
        if (bat.index_start>mesh.indices.size() ||
            bat.tri_count>(mesh.indices.size()-bat.index_start)/3) continue;
        if (section.bsp && (bat.source_triangle>section.faces.size() ||
            bat.tri_count>section.faces.size()-bat.source_triangle)) continue;

        std::string low = bat.texture_name;
        for (char& ch : low) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));

        // Skip soft foliage / distant backdrop billboards from solid collision
        if (low.find("listva") != std::string::npos ||
            low.find("kust") != std::string::npos ||
            low.find("bg_kri") != std::string::npos) {
            continue;
        }

        bool is_asphalt = (low.find("asphalt") != std::string::npos ||
                           low.find("road") != std::string::npos ||
                           low.find("dorog") != std::string::npos);
        // Drive grip is set by the tyre. The demonstration does not reduce
        // acceleration by material name when the car crosses the grass.
        const float surf_friction=road_material_?road_material_->friction:1.f;

        for (uint32_t t = 0; t < bat.tri_count; ++t) {
            uint32_t i0 = mesh.indices[bat.index_start + t * 3 + 0];
            uint32_t i1 = mesh.indices[bat.index_start + t * 3 + 1];
            uint32_t i2 = mesh.indices[bat.index_start + t * 3 + 2];
            if(std::max({i0,i1,i2})>=mesh.vertices.size())continue;
            Vec3 p0{mesh.vertices[i0].x, mesh.vertices[i0].y, mesh.vertices[i0].z};
            Vec3 p1{mesh.vertices[i1].x, mesh.vertices[i1].y, mesh.vertices[i1].z};
            Vec3 p2{mesh.vertices[i2].x, mesh.vertices[i2].y, mesh.vertices[i2].z};
            if (world_transform) {
                p0 = transformPoint(p0, basis);
                p1 = transformPoint(p1, basis);
                p2 = transformPoint(p2, basis);
            }

            Vec3 e1{p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
            Vec3 e2{p2.x - p0.x, p2.y - p0.y, p2.z - p0.z};
            Vec3 n{
                e1.y * e2.z - e1.z * e2.y,
                e1.z * e2.x - e1.x * e2.z,
                e1.x * e2.y - e1.y * e2.x
            };
            float area2 = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
            if (area2 < 1e-4f) continue;
            n.x /= area2; n.y /= area2; n.z /= area2;

            float abs_ny = std::abs(n.y);
            bool is_road = (abs_ny >= 0.52f);
            bool is_wall = (abs_ny < 0.52f);
            if (is_road && n.y < 0.0f) {
                n.x = -n.x; n.y = -n.y; n.z = -n.z;
            }
            if (bat.alpha_blend && is_road) continue;

            CollisionTri ct;
            ct.a = p0; ct.b = p1; ct.c = p2;
            ct.normal = n;
            ct.mesh=space;
            for (auto v : {&p0,&p1,&p2}) {
                v->x+=origin.x; v->y+=origin.y; v->z+=origin.z;
            }
            ct.min_x = std::min({p0.x, p1.x, p2.x});
            ct.max_x = std::max({p0.x, p1.x, p2.x});
            ct.min_y = std::min({p0.y, p1.y, p2.y});
            ct.max_y = std::max({p0.y, p1.y, p2.y});
            ct.min_z = std::min({p0.z, p1.z, p2.z});
            ct.max_z = std::max({p0.z, p1.z, p2.z});
            ct.friction = surf_friction;
            ct.is_wall = is_wall;

            uint32_t tid = static_cast<uint32_t>(tris_.size());
            tris_.push_back(ct);
            if(section.bsp) {
                section.faces[bat.source_triangle+t]=tid;
                section.low={std::min(section.low.x,ct.min_x),std::min(section.low.y,ct.min_y),
                             std::min(section.low.z,ct.min_z)};
                section.high={std::max(section.high.x,ct.max_x),std::max(section.high.y,ct.max_y),
                              std::max(section.high.z,ct.max_z)};
            }

            int cx0 = static_cast<int>(std::floor(ct.min_x / CELL_SIZE));
            int cx1 = static_cast<int>(std::floor(ct.max_x / CELL_SIZE));
            int cz0 = static_cast<int>(std::floor(ct.min_z / CELL_SIZE));
            int cz1 = static_cast<int>(std::floor(ct.max_z / CELL_SIZE));
            if ((cx1 - cx0) <= 128 && (cz1 - cz0) <= 128) {
                auto& target_grid = is_wall ? wall_grid_ : road_grid_;
                for (int cx = cx0; cx <= cx1; ++cx) {
                    for (int cz = cz0; cz <= cz1; ++cz) {
                        target_grid[cellKey(cx, cz)].push_back(tid);
                    }
                }
            }

            if (is_wall) ++wall_tri_count_;
            else ++road_tri_count_;

            if (!has_spawn_ && is_road && is_asphalt && area2 > 4.0f) {
                default_spawn_ = {
                    (p0.x + p1.x + p2.x) / 3.0f,
                    (p0.y + p1.y + p2.y) / 3.0f + 0.35f,
                    (p0.z + p1.z + p2.z) / 3.0f
                };
                has_spawn_ = true;
            }
        }
    }

    if (!has_spawn_ && !tris_.empty()) {
        for (const auto& tri : tris_) {
            if (!tri.is_wall) {
                const auto ct=worldTriangle(tri);
                default_spawn_ = {
                    (ct.a.x + ct.b.x + ct.c.x) / 3.0f,
                    (ct.a.y + ct.b.y + ct.c.y) / 3.0f + 0.35f,
                    (ct.a.z + ct.b.z + ct.c.z) / 3.0f
                };
                has_spawn_ = true;
                break;
            }
        }
    }
}

CollisionTri PhysWorld::worldTriangle(const CollisionTri& t) const {
    CollisionTri result=t;
    const Vec3 origin=sections_[t.mesh].origin;
    for (auto p : {&result.a,&result.b,&result.c}) {
        p->x+=origin.x; p->y+=origin.y; p->z+=origin.z;
    }
    result.mesh=0;
    return result;
}

bool PhysWorld::sampleGround(float x, float z, float ref_y, GroundHit& out_hit) const {
    int cx = static_cast<int>(std::floor(x / CELL_SIZE));
    int cz = static_cast<int>(std::floor(z / CELL_SIZE));
    auto it = road_grid_.find(cellKey(cx, cz));
    if (it == road_grid_.end()) return false;

    bool found = false;
    float best_y = -1e9f;
    // A downward ray must never hit the ceiling of a multi-level car park.
    const float ceiling_y = ref_y + 1e-4f;

    for (uint32_t tid : it->second) {
        const auto t = worldTriangle(tris_[tid]);
        if (x < t.min_x - 0.04f || x > t.max_x + 0.04f ||
            z < t.min_z - 0.04f || z > t.max_z + 0.04f) continue;

        float denom = (t.b.z - t.c.z) * (t.a.x - t.c.x) + (t.c.x - t.b.x) * (t.a.z - t.c.z);
        if (std::abs(denom) < 1e-6f) continue;
        float w1 = ((t.b.z - t.c.z) * (x - t.c.x) + (t.c.x - t.b.x) * (z - t.c.z)) / denom;
        float w2 = ((t.c.z - t.a.z) * (x - t.c.x) + (t.a.x - t.c.x) * (z - t.c.z)) / denom;
        float w3 = 1.0f - w1 - w2;
        if (w1 >= -1e-4f && w2 >= -1e-4f && w3 >= -1e-4f) {
            float y = t.c.y + w1 * (t.a.y - t.c.y) + w2 * (t.b.y - t.c.y);
            if (y <= ceiling_y && y > best_y) {
                best_y = y;
                out_hit.y = y;
                out_hit.normal = t.normal;
                out_hit.friction = t.friction;
                found = true;
            }
        }
    }
    return found;
}

bool PhysWorld::sampleGroundHeight(float x, float z, float ref_y, float& out_y) const {
    GroundHit gh;
    if (!sampleGround(x, z, ref_y, gh)) return false;
    out_y = gh.y;
    return true;
}

bool PhysWorld::collideSphereWalls(const Vec3& center, float radius, WallContact& out_contact) const {
    int cx0 = static_cast<int>(std::floor((center.x - radius) / CELL_SIZE));
    int cx1 = static_cast<int>(std::floor((center.x + radius) / CELL_SIZE));
    int cz0 = static_cast<int>(std::floor((center.z - radius) / CELL_SIZE));
    int cz1 = static_cast<int>(std::floor((center.z + radius) / CELL_SIZE));

    bool hit = false;
    float best_pen = 0.0f;
    float r2 = radius * radius;

    for (int cx = cx0; cx <= cx1; ++cx) {
        for (int cz = cz0; cz <= cz1; ++cz) {
            auto it = wall_grid_.find(cellKey(cx, cz));
            if (it == wall_grid_.end()) continue;

            for (uint32_t tid : it->second) {
                const auto t = worldTriangle(tris_[tid]);
                if (center.x + radius < t.min_x || center.x - radius > t.max_x ||
                    center.y + radius < t.min_y || center.y - radius > t.max_y ||
                    center.z + radius < t.min_z || center.z - radius > t.max_z) {
                    continue;
                }

                Vec3 q = closestPointOnTriangle(center, t.a, t.b, t.c);
                Vec3 diff{center.x - q.x, center.y - q.y, center.z - q.z};
                // Horizontal wall response (prevent low edges from launching car vertically)
                float dist2 = diff.x * diff.x + diff.y * diff.y + diff.z * diff.z;
                if (dist2 < r2 && dist2 > 1e-8f) {
                    float dist = std::sqrt(dist2);
                    float pen = radius - dist;
                    if (pen > best_pen) {
                        Vec3 n{diff.x / dist, 0.0f, diff.z / dist};
                        float nl = std::sqrt(n.x * n.x + n.z * n.z);
                        if (nl > 1e-4f) {
                            n.x /= nl; n.z /= nl;
                            best_pen = pen;
                            out_contact.point = q;
                            out_contact.normal = n;
                            out_contact.penetration = pen;
                            hit = true;
                        }
                    }
                }
            }
        }
    }
    return hit;
}

Vec3 PhysWorld::findSpawnPoint() const {
    return default_spawn_;
}

} // namespace artyshock
