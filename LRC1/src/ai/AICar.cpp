#include "AICar.hpp"
#include <algorithm>
#include <limits>
#include <cctype>
#include <cmath>
#include <cstring>

namespace artyshock {
namespace {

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

bool rd_str(const uint8_t* buf, size_t len, size_t& pos, std::string& out) {
    if (pos >= len) return false;
    uint8_t sl = buf[pos++];
    if (pos + sl > len) return false;
    out.assign(reinterpret_cast<const char*>(buf + pos), sl);
    pos += sl;
    return true;
}

float distanceXZ(const Vec3& a, const Vec3& b) {
    return std::hypot(a.x - b.x, a.z - b.z);
}

// Each clamped section is one Bezier span. Evaluate the basis and its
// derivatives in the same recurrence. Taking finite differences of world
// coordinates changes arc length slightly on the long embankment sections.
template<int order=0>
Vec3 bezierSpan(const std::vector<Vec3>& p, float t) {
    if(p.empty() || p.size()>32)return {};
    float w[32]={1}, v[32]={}, a[32]={};
    const float u=1-t;
    for(size_t i=1;i<p.size();++i) {
        for(size_t j=i;j>0;--j) {
            if constexpr(order>=2)
                a[j]=(u*a[j]-2*v[j])+(t*a[j-1]+2*v[j-1]);
            if constexpr(order>=1)
                v[j]=(u*v[j]-w[j])+(t*v[j-1]+w[j-1]);
            w[j]=u*w[j]+t*w[j-1];
        }
        if constexpr(order>=2)a[0]=u*a[0]-2*v[0];
        if constexpr(order>=1)v[0]=u*v[0]-w[0];
        w[0]*=u;
    }
    const auto* weights=order==0 ? w : order==1 ? v : a;
    Vec3 point{};
    for(size_t i=0;i<p.size();++i) {
        point.x+=weights[i]*p[i].x;
        point.z+=weights[i]*p[i].z;
    }
    return point;
}

Vec3 junctionHandle(const Vec3& end,const Vec3& adjacent,const Vec3& across) {
    using namespace dynamics;
    return end + unit(adjacent-across)*(.5f*distanceXZ(adjacent,end));
}

// Close the two open ends of the embankment with tangent-continuous turns.
// The demo's roads.rff has parallel outbound/return lanes, but no turn geometry.
void appendTurn(AILane& lane, const AILane& next) {
    const Vec3 a = lane.sampled_pts.back();
    const Vec3 b = next.sampled_pts.front();
    const Vec3 before = lane.sampled_pts[lane.sampled_pts.size() - 2];
    const Vec3 after = next.sampled_pts[1];
    const float handle = distanceXZ(a, b) * (2.0f / 3.0f);
    const float k0 = handle / std::max(0.001f, distanceXZ(before, a));
    const float k1 = handle / std::max(0.001f, distanceXZ(b, after));
    for (int i = 1; i <= 36; ++i) {
        const float t = float(i) / 36.0f, u = 1.0f - t;
        auto bezier = [&](float p, float q, float prev, float follow) {
            return p + (q - p) * t * t * (3 - 2 * t)
                   + 3 * t * u * (u * k0 * (p - prev) - t * k1 * (follow - q));
        };
        Vec3 pt{bezier(a.x, b.x, before.x, after.x), 0.0f, bezier(a.z, b.z, before.z, after.z)};
        lane.total_length_m += distanceXZ(pt, lane.sampled_pts.back());
        lane.sampled_pts.push_back(pt);
        lane.cumulative_len.push_back(lane.total_length_m);
    }
}

// Limit speed for the whole braking horizon, including the next lane. Sampling
// only one point beyond the bend lets cars enter a tight U-turn at highway speed.
float bendSpeed(const AIRout& network, const AILane& lane, float dist, float speed,
                float lateral_accel, float braking) {
    auto* section = &lane;
    float limit_sq = speed * speed;
    const float look_ahead = std::min(100.0f, 4.0f + limit_sq / (2 * braking));
    for (float d = 0; d < look_ahead; d += 2.0f, dist += 2.0f) {
        if (dist >= section->total_length_m) {
            if (section->next_lane_ids.empty()) break;
            dist -= section->total_length_m;
            section = network.lanes[section->next_lane_ids.front()].get();
        }
        Vec3 point{};
        float yaw, curvature;
        section->evalAtDistance(dist, point, yaw, curvature);
        float corner_sq = lateral_accel / std::max(0.001f, std::abs(curvature));
        limit_sq = std::min(limit_sq, corner_sq + 2 * braking * std::max(0.0f, d - 2.0f));
    }
    return std::sqrt(limit_sq);
}

} // namespace

float AILane::speedFactor() const {
    // The innermost lane is fastest on a multi-lane road.
    if (strips_per_direction<2 || !strip) return 1.f;
    float rank = strip < strips_per_direction ? float(strip) : float(2*strips_per_direction-1-strip);
    return .85f + .3f*(rank/float(strips_per_direction-1) - .5f);
}

float AILane::lengthTo(float t) const {
    // Five levels of Romberg integration over the length of the tangent.
    auto speed = [&](float k){return dynamics::length(bezierSpan<1>(spline_,k));};
    float prev[5]={.5f*t*(speed(0)+speed(t))};
    unsigned segments=1;
    for (unsigned order=1;order<5;++order,segments*=2) {
        float step=t/float(segments);
        float sum=0;
        for (unsigned j=0;j<segments;++j) sum+=speed((float(j)+.5f)*step);
        float estimate=.5f*(prev[0]+step*sum);
        for (unsigned col=0,factor=4;col<order;++col,factor*=4) {
            float refined=(float(factor)*estimate-prev[col])/float(factor-1);
            prev[col]=estimate;
            estimate=refined;
        }
        prev[order]=estimate;
    }
    return prev[4];
}

void AILane::buildArcLengthTable(const AILane* before, const AILane* after) {
    sampled_pts.clear();
    cumulative_len.clear();
    spline_.clear();
    total_length_m=span_length_=0;
    const auto n=ctrl_pts.size();
    if (n<2) return;
    if (n>30) {
        // Long, non-demo polylines still support the editor and route queries.
        sampled_pts=ctrl_pts;
        cumulative_len.push_back(0);
        for (size_t i=1;i<n;++i) {
            total_length_m+=distanceXZ(ctrl_pts[i],ctrl_pts[i-1]);
            cumulative_len.push_back(total_length_m);
        }
        return;
    }
    spline_.push_back(ctrl_pts.front());
    if (before && before->ctrl_pts.size()>=2)
        spline_.push_back(junctionHandle(ctrl_pts.front(),ctrl_pts[1],before->ctrl_pts[before->ctrl_pts.size()-2]));
    spline_.insert(spline_.end(),ctrl_pts.begin()+1,ctrl_pts.end()-1);
    if (after && after->ctrl_pts.size()>=2)
        spline_.push_back(junctionHandle(ctrl_pts.back(),ctrl_pts[n-2],after->ctrl_pts[1]));
    spline_.push_back(ctrl_pts.back());
    span_length_=total_length_m=lengthTo(1);
    // Spatial queries use a small polyline. Motion solves distance directly.
    int steps=std::clamp(int(std::min(512.f,span_length_*.5f)),16,512);
    for (int i=0;i<=steps;++i) {
        float t=float(i)/float(steps);
        sampled_pts.push_back(bezierSpan(spline_,t));
        cumulative_len.push_back(i==steps ? span_length_ : lengthTo(t));
    }
}

void AILane::evalAtDistance(float dist_m, Vec3& out_pos, float& out_yaw, float& out_curvature, Vec3* direction) const {
    out_curvature = 0.0f;
    if (sampled_pts.size() < 2) {
        if (!sampled_pts.empty()) out_pos = sampled_pts[0];
        out_yaw = 0.0f;
        return;
    }

    float d = std::clamp(dist_m, 0.0f, total_length_m);
    if (d<=span_length_ && span_length_>0) {
        float t=d/span_length_;
        for (int k=0;k<32;++k) {
            const float delta=lengthTo(t)-d;
            if (std::abs(delta)<.01f) break;
            const float speed=dynamics::length(bezierSpan<1>(spline_,t));
            if (speed<1.e-5f) break;
            t=std::clamp(t-delta/speed,0.f,1.f);
        }
        out_pos=bezierSpan(spline_,t);
        const Vec3 v=bezierSpan<1>(spline_,t), a=bezierSpan<2>(spline_,t);
        const float speed=dynamics::length(v);
        if(direction)*direction=dynamics::unit(v);
        out_yaw=std::atan2(v.x,v.z);
        out_curvature=(v.z*a.x-v.x*a.z)/std::max(1.e-6f,speed*speed*speed);
        return;
    }
    auto it = std::lower_bound(cumulative_len.begin(), cumulative_len.end(), d);
    size_t idx = (it == cumulative_len.end()) ? (sampled_pts.size() - 1) : static_cast<size_t>(it - cumulative_len.begin());
    if (idx == 0) idx = 1;

    float d0 = cumulative_len[idx - 1];
    float d1 = cumulative_len[idx];
    float alpha = (d1 > d0 + 1e-5f) ? ((d - d0) / (d1 - d0)) : 0.0f;

    const Vec3& a = sampled_pts[idx - 1];
    const Vec3& b = sampled_pts[idx];
    out_pos.x = a.x + (b.x - a.x) * alpha;
    out_pos.z = a.z + (b.z - a.z) * alpha;

    // Blend tangents rather than snapping heading at each sampled point.
    auto heading = [&](size_t i) {
        const auto& p = sampled_pts[i - 1];
        const auto& q = sampled_pts[i];
        return std::atan2(q.x - p.x, q.z - p.z);
    };
    const float yaw = heading(idx);
    const float prev = idx > 1 ? std::remainder(heading(idx - 1) - yaw, 6.2831853f) : 0.0f;
    const float next = idx + 1 < sampled_pts.size() ?
        std::remainder(heading(idx + 1) - yaw, 6.2831853f) : 0.0f;
    out_yaw = yaw + 0.5f * (prev + alpha * (next - prev));
    out_curvature = 0.5f * (next - prev) / std::max(0.05f, d1 - d0);
}

bool AIRout::loadFromRffBytes(const std::vector<uint8_t>& rff_bytes, bool mark_as_race_trace) {
    using namespace dynamics;
    if (rff_bytes.size() < 12) return false;
    const uint8_t* b = rff_bytes.data();
    size_t len = rff_bytes.size();
    size_t pos = 0;

    uint32_t ver = rd_u32(b + pos); pos += 4;
    (void)ver;
    uint32_t n_roads = rd_u32(b + pos); pos += 4;
    if (n_roads > 1024) return false;

    for (uint32_t r = 0; r < n_roads; ++r) {
        if (pos + 4 > len) return false;
        pos += 4;
        std::string rname, prev_n, next_n;
        if (!rd_str(b, len, pos, rname)) return false;
        if (pos + 12 > len) return false;
        float spd = rd_f32(b + pos + 4);
        uint32_t split = rd_u32(b + pos + 8);
        pos += 12;
        if (!rd_str(b, len, pos, prev_n)) return false;
        if (!rd_str(b, len, pos, next_n)) return false;
        if (pos + 28 > len) return false;
        const Vec3 hi{rd_f32(b+pos),rd_f32(b+pos+4),rd_f32(b+pos+8)};
        const Vec3 lo{rd_f32(b+pos+12),rd_f32(b+pos+16),rd_f32(b+pos+20)};
        const Vec3 center=(hi+lo)*.5f;
        const float radius=length(hi-center);
        Ptr<AIRoad> road(new AIRoad);
        road->name=rname;
        road->center=center;
        road->radius=radius;
        road->speed_limit_ms=std::clamp(spd,8.f,22.f);
        road->previous=prev_n;
        road->next=next_n;
        roads.push_back(road);
        pos += 24;
        uint32_t n_curves = rd_u32(b + pos); pos += 4;
        if (n_curves > 256) return false;

        for (uint32_t c = 0; c < n_curves; ++c) {
            if (pos + 4 > len) return false;
            pos += 4;
            std::string cname;
            if (!rd_str(b, len, pos, cname)) return false;
            if (pos + 4 > len) return false;
            uint32_t n_pts = rd_u32(b + pos); pos += 4;
            if (n_pts > 4096 || pos + size_t(n_pts) * 8 > len) return false;

            Ptr<AIBSplineLane> lane(new AIBSplineLane());
            lane->name = cname;
            lane->road_name = rname;
            lane->road_center=center;
            lane->road_radius=radius;
            lane->strip=c;
            lane->strips_per_direction=std::clamp(split,1u,n_curves);
            lane->speed_limit_ms = road->speed_limit_ms;
            lane->is_race_trace = mark_as_race_trace;
            lane->ctrl_pts.resize(n_pts);
            for (uint32_t p = 0; p < n_pts; ++p) {
                lane->ctrl_pts[p] = {rd_f32(b + pos + p * 8), 0.0f, rd_f32(b + pos + p * 8 + 4)};
            }
            pos += size_t(n_pts) * 8;
            lane->buildArcLengthTable();
            if (lane->total_length_m > 3.0f) {
                road->lane_ids.push_back(static_cast<uint32_t>(lanes.size()));
                lanes.push_back(lane);
            }
        }
    }

    if (pos + 4 <= len) {
        uint32_t n_isects = rd_u32(b + pos); pos += 4;
        if (n_isects <= 1024) {
            for (uint32_t is = 0; is < n_isects; ++is) {
                if (pos + 4 > len) break;
                pos += 4;
                std::string iname;
                if (!rd_str(b, len, pos, iname)) break;
                if (pos + 36 > len) break;
                float spd = rd_f32(b + pos + 4);
                Vec3 bmax{rd_f32(b + pos + 8),  rd_f32(b + pos + 12), rd_f32(b + pos + 16)};
                Vec3 bmin{rd_f32(b + pos + 20), rd_f32(b + pos + 24), rd_f32(b + pos + 28)};
                pos += 8 + 24;
                uint32_t n_curves = rd_u32(b + pos); pos += 4;
                if (n_curves > 256) break;

                Ptr<AIIntersection> isect(new AIIntersection());
                isect->name = iname;
                isect->speed_limit_ms = std::clamp(spd, 7.0f, 16.0f);
                isect->center = {(bmax.x + bmin.x) * 0.5f, 0.0f, (bmax.z + bmin.z) * 0.5f};

                Vec3 sum_pts{};
                size_t cnt_pts = 0;

                for (uint32_t c = 0; c < n_curves; ++c) {
                    if (pos + 4 > len) break;
                    pos += 4;
                    std::string cname;
                    if (!rd_str(b, len, pos, cname)) break;
                    if (pos + 4 > len) break;
                    uint32_t n_pts = rd_u32(b + pos); pos += 4;
                    if (n_pts > 4096 || pos + size_t(n_pts) * 8 > len) break;

                    Ptr<AIBSplineLane> lane(new AIBSplineLane());
                    lane->name = cname;
                    lane->road_name = iname;
                    lane->road_center=(bmax+bmin)*.5f;
                    lane->road_radius=length(bmax-lane->road_center);
                    lane->speed_limit_ms = isect->speed_limit_ms;
                    lane->is_race_trace = mark_as_race_trace;
                    lane->ctrl_pts.resize(n_pts);
                    for (uint32_t p = 0; p < n_pts; ++p) {
                        lane->ctrl_pts[p] = {rd_f32(b + pos + p * 8), 0.0f, rd_f32(b + pos + p * 8 + 4)};
                        sum_pts.x += lane->ctrl_pts[p].x;
                        sum_pts.z += lane->ctrl_pts[p].z;
                        ++cnt_pts;
                    }
                    pos += size_t(n_pts) * 8;
                    lane->buildArcLengthTable();
                    if (lane->total_length_m > 2.0f) {
                        isect->lane_ids.push_back(static_cast<uint32_t>(lanes.size()));
                        lanes.push_back(lane);
                    }
                }
                if (cnt_pts > 0) {
                    isect->center = {sum_pts.x / float(cnt_pts), 0.0f, sum_pts.z / float(cnt_pts)};
                }

                if (pos + 4 <= len) {
                    uint32_t n_conf = rd_u32(b + pos); pos += 4;
                    for (uint32_t cf = 0; cf < n_conf && pos < len; ++cf) {
                        std::string tmp;
                        if (!rd_str(b, len, pos, tmp) || pos + 4 > len) break;
                        uint32_t mc = rd_u32(b + pos); pos += 4;
                        for (uint32_t m = 0; m < mc && pos < len; ++m) {
                            if (!rd_str(b, len, pos, tmp)) break;
                        }
                    }
                }
                intersections.push_back(isect);
            }
        }
    }

    buildTopologyLinks();
    return !lanes.empty();
}

void AIRout::buildTopologyLinks() {
    // Rebuild from source control points on every load: roads and trace1 are
    // added separately and previously generated connectors must not accumulate.
    for (auto& lane : lanes) {
        lane->buildArcLengthTable();
        lane->next_lane_ids.clear();
    }
    for (uint32_t i = 0; i < lanes.size(); ++i) {
        auto& lane = *lanes[i];
        const auto& end = lane.sampled_pts.back();
        for (uint32_t j = 0; j < lanes.size(); ++j) {
            const auto& candidate = *lanes[j];
            if (candidate.is_race_trace != lane.is_race_trace) continue;
            // Junction endpoints in the RFF are shared exactly. An 18 m
            // proximity search also picks adjacent lanes and opposite traffic.
            if (distanceXZ(end, candidate.sampled_pts.front()) < 0.05f)
                lane.next_lane_ids.push_back(j);
        }
    }

    for (uint32_t i=0;i<lanes.size();++i) {
        auto& lane=*lanes[i];
        const AILane* before=nullptr;
        for (const auto& other:lanes) {
            const auto& links=other->next_lane_ids;
            if (std::find(links.begin(),links.end(),i)!=links.end()) {
                before=other.get();
                break;
            }
        }
        const AILane* after=lane.next_lane_ids.empty()?nullptr:lanes[lane.next_lane_ids.front()].get();
        lane.buildArcLengthTable(before,after);
    }

    // RFF lists parallel lanes across the road in order. Connect outer to
    // outer and inner to inner, keeping all turns concentric and on pavement.
    for (uint32_t i = 0; i < lanes.size(); ++i) {
        auto& lane = *lanes[i];
        if (lane.is_race_trace || !lane.next_lane_ids.empty()) continue;
        const Vec3 end = lane.sampled_pts.back();
        std::vector<uint32_t> returns;
        size_t ordinal = 0;
        for (uint32_t j = 0; j < lanes.size(); ++j) {
            const auto& other = *lanes[j];
            if (i == j || other.is_race_trace || other.road_name != lane.road_name) continue;
            if (distanceXZ(end, other.ctrl_pts.front()) < 22.0f) {
                const auto& prev = lane.sampled_pts[lane.sampled_pts.size() - 2];
                const auto& start = other.sampled_pts.front();
                const auto& after = other.sampled_pts[1];
                float alignment = (end.x - prev.x) * (after.x - start.x) + (end.z - prev.z) * (after.z - start.z);
                if (alignment < 0.0f) returns.push_back(j);
            }
            else if (j < i && distanceXZ(end, other.ctrl_pts.back()) < 22.0f) ++ordinal;
        }
        if (ordinal >= returns.size()) continue;
        const uint32_t next = returns[returns.size() - 1 - ordinal];
        appendTurn(lane, *lanes[next]);
        lane.next_lane_ids.push_back(next);
    }

    // Do not divert cars into unbuilt side streets. Remove dead ends back
    // through the junction until every remaining link has an onward path.
    bool changed;
    do {
        changed = false;
        for (auto& lane : lanes) {
            auto& links = lane->next_lane_ids;
            auto last = std::remove_if(links.begin(), links.end(),
                [&](uint32_t id) { return lanes[id]->next_lane_ids.empty(); });
            if (last != links.end()) {
                links.erase(last, links.end());
                changed = true;
            }
        }
    } while (changed);
}

AITrafficLightSet::SignalState AITrafficLightSet::stateForGroup(int group, uint32_t isect_idx) const {
    float phase_offset = static_cast<float>((isect_idx * 7) % 16) + (group == 1 ? 16.0f : 0.0f);
    float t = std::fmod(cycle_time + phase_offset, CYCLE_PERIOD);
    if (t < 11.5f) return SignalState::Green;
    if (t < 13.5f) return SignalState::GreenBlink;
    if (t < 16.0f) return SignalState::Yellow;
    if (t < 29.8f) return SignalState::Red;
    return SignalState::RedYellow;
}

bool AITrafficLightSet::shouldStop(int group, uint32_t isect_idx) const {
    SignalState s = stateForGroup(group, isect_idx);
    return (s == SignalState::Yellow || s == SignalState::Red || s == SignalState::RedYellow);
}

Mat4 AIAmbientCar::rootWorldMatrix() const {
    // The scene node is published at the driver target. The interpolated
    // body between ticks is used only by the contact solver.
    return (near_camera || dynamic) ? driver_pose : simulationPose();
}

Mat4 AIAmbientCar::simulationPose() const {
    float cy = std::cos(yaw), sy = std::sin(yaw);
    float cp = std::cos(pitch), sp = std::sin(pitch);
    float cr = std::cos(roll), sr = std::sin(roll);

    Mat4 car_world{};
    car_world.m[0]  = cr * cy + sr * sp * sy;
    car_world.m[1]  = sr * cp;
    car_world.m[2]  = -cr * sy + sr * sp * cy;
    car_world.m[3]  = 0.0f;

    car_world.m[4]  = -sr * cy + cr * sp * sy;
    car_world.m[5]  = cr * cp;
    car_world.m[6]  = sr * sy + cr * sp * cy;
    car_world.m[7]  = 0.0f;

    car_world.m[8]  = cp * sy;
    car_world.m[9]  = -sp;
    car_world.m[10] = cp * cy;
    car_world.m[11] = 0.0f;

    car_world.m[12] = position.x;
    car_world.m[13] = position.y;
    car_world.m[14] = position.z;
    car_world.m[15] = 1.0f;

    return car_world;
}

Mat4 AIAmbientCar::chassisWorldMatrix(const TrafficArchetype& arch) const {
    return multiplyMat4(arch.body_local_mat, rootWorldMatrix());
}

Mat4 AIAmbientCar::wheelWorldMatrix(const TrafficArchetype& arch, int wheel_index, const Mat4& part_local) const {
    int idx = wheel_index & 3;
    const Vec3& lo = arch.wheel_mounts[idx];
    float steer = (idx < 2) ? steer_angle : 0.0f;
    float cy = std::cos(steer), sy = std::sin(steer);
    float cs = std::cos(wheel_spin), ss = std::sin(wheel_spin);

    Mat4 spin_steer{};
    spin_steer.m[0]  = cy;       spin_steer.m[1]  = 0.0f; spin_steer.m[2]  = -sy;     spin_steer.m[3]  = 0.0f;
    spin_steer.m[4]  = ss * sy;  spin_steer.m[5]  = cs;   spin_steer.m[6]  = ss * cy; spin_steer.m[7]  = 0.0f;
    spin_steer.m[8]  = cs * sy;  spin_steer.m[9]  = -ss;  spin_steer.m[10] = cs * cy; spin_steer.m[11] = 0.0f;

    spin_steer.m[12] = lo.x;
    spin_steer.m[13] = lo.y;
    spin_steer.m[14] = lo.z;
    spin_steer.m[15] = 1.0f;

    // Mounts are relative to the same rolling/pitching body as the shell.
    return multiplyMat4(part_local, multiplyMat4(spin_steer, rootWorldMatrix()));
}

bool AITrafficManager::addRffNetwork(const std::vector<uint8_t>& rff_bytes, bool is_race_trace) {
    return network_.loadFromRffBytes(rff_bytes, is_race_trace);
}

bool AITrafficManager::loadOpponentPresets(const std::vector<uint8_t>& states_bin,
                                           const EntityStateSlice& slice) {
    opponent_presets_.clear();
    if (slice.state_offsets.empty() || slice.end_offset > states_bin.size()) return false;
    const uint8_t* b = states_bin.data();

    // TOpponent stores state slices (e.g. state 1 @ 19689..19780 Geo_brabus, state 2 @ 19780..19870 Geo_nexia)
    std::vector<std::pair<size_t, size_t>> ranges;
    for (size_t i = 0; i < slice.state_offsets.size(); ++i) {
        size_t s = slice.state_offsets[i].second;
        size_t e = (i + 1 < slice.state_offsets.size()) ? slice.state_offsets[i + 1].second : slice.end_offset;
        if (e > s + 40 && e <= slice.end_offset) {
            ranges.emplace_back(s, e);
        }
    }

    for (const auto& [s, e] : ranges) {
        size_t pos = s;
        OpponentPreset pr;
        if (!rd_str(b, e, pos, pr.geo_entity_name)) continue;
        if (pos + 80 > e) continue;
        pr.steer_gain         = rd_f32(b + pos + 0);
        pr.steer_damp         = rd_f32(b + pos + 4);
        pr.corner_lat_g       = rd_f32(b + pos + 8);
        pr.accel_cruise       = std::abs(rd_f32(b + pos + 16));
        pr.accel_max          = std::abs(rd_f32(b + pos + 20));
        pr.brake_max          = std::abs(rd_f32(b + pos + 24));
        pr.catchup_aggression = std::clamp(rd_f32(b + pos + 60), 0.2f, 1.5f);
        pr.overtake_offset_m  = std::clamp(rd_f32(b + pos + 76), 1.5f, 3.5f);
        opponent_presets_.push_back(std::move(pr));
    }
    return !opponent_presets_.empty();
}

void AITrafficManager::registerArchetype(TrafficArchetype arch) {
    if (arch.body_mesh) {
        archetypes_.push_back(std::move(arch));
    }
}

void AITrafficManager::clear() {
    cars_.clear();
    driver_order_.clear();
    loaded_lanes_.clear();
    opponent_car_ = Ptr<AIOpponentCar>{};
    opponent_presets_.clear();
    traffic_lights_.posts.clear();
    traffic_lights_.cycle_time = 0;
    race_route_.clear();
    race_start_m_ = race_length_m_ = player_race_dist_m_ = opponent_gap_m_ = 0;
    player_race_pos_ = 1;
    population_.clear();
    population_limit_=15;
    seed_=1234;
    archetypes_.clear();
    network_.lanes.clear();
    network_.roads.clear();
    network_.intersections.clear();
}

size_t AITrafficManager::activeCarCount() const {
    size_t n = 0;
    for (const auto& c : cars_) if (c && c->active) ++n;
    if (opponent_car_ && opponent_car_->active) ++n;
    return n;
}

bool AITrafficManager::findPlayerSpawnOnRoad(const PhysWorld* world, Vec3& out_pos, float& out_yaw) const {
    if (network_.lanes.empty()) return false;
    const AIBSplineLane* best = nullptr;
    for (const auto& l : network_.lanes) {
        if (l->is_race_trace || l->next_lane_ids.empty()) continue;
        if (!best) best = l.get();
        if (l->road_name == "_road2" && l->name == "curve8") {
            best = l.get();
            break;
        }
    }
    float curv = 0.0f;
    if (!best) return false;
    best->evalAtDistance(std::min(25.0f, best->total_length_m * 0.15f), out_pos, out_yaw, curv);
    float gy = 0.0f;
    if (world && !world->sampleGroundHeight(out_pos.x, out_pos.z, 0.5f, gy)) return false;
    out_pos.y = gy + 0.35f;
    return true;
}

void AITrafficManager::buildTrafficLightPosts(const PhysWorld* world) {
    traffic_lights_.posts.clear();
    if (network_.intersections.empty()) return;

    // Map intersection lanes so we can detect road lanes whose next_lane enters an intersection
    std::unordered_map<uint32_t, uint32_t> lane_to_isect;
    for (uint32_t isi = 0; isi < network_.intersections.size(); ++isi) {
        for (uint32_t lid : network_.intersections[isi]->lane_ids) {
            lane_to_isect[lid] = isi;
        }
    }

    for (size_t li = 0; li < network_.lanes.size(); ++li) {
        auto& lane = *network_.lanes[li];
        lane.stop_light_group = -1;
        if (lane.is_race_trace || lane_to_isect.count(static_cast<uint32_t>(li))) continue; // skip internal turn curves

        uint32_t target_isect = UINT32_MAX;
        for (uint32_t nxt : lane.next_lane_ids) {
            auto it = lane_to_isect.find(nxt);
            if (it != lane_to_isect.end()) {
                target_isect = it->second;
                break;
            }
        }
        if (target_isect == UINT32_MAX || lane.sampled_pts.size() < 2) continue;

        const Vec3& end_p = lane.sampled_pts.back();
        const Vec3& prev_p = lane.sampled_pts[lane.sampled_pts.size() - 2];
        float end_yaw = std::atan2(end_p.x - prev_p.x, end_p.z - prev_p.z);

        // Group orthogonal directions into Phase 0 (|cos| >= |sin|) vs Phase 1 (|sin| > |cos|)
        int group = (std::abs(std::cos(end_yaw)) >= std::abs(std::sin(end_yaw))) ? 0 : 1;
        lane.stop_light_group = group;
        lane.stop_isect_idx = target_isect;

        // Deduplicate signal posts within 9m of an existing post for the same intersection/phase
        Vec3 rgt{std::cos(end_yaw), 0.0f, -std::sin(end_yaw)};
        Vec3 post_xz{end_p.x + rgt.x * 3.6f, 0.0f, end_p.z + rgt.z * 3.6f};
        bool dup = false;
        for (const auto& existing : traffic_lights_.posts) {
            if (existing.isect_idx != target_isect || existing.phase_group != group) continue;
            float dx = existing.base_pos.x - post_xz.x;
            float dz = existing.base_pos.z - post_xz.z;
            if (dx * dx + dz * dz < 9.5f * 9.5f) { dup = true; break; }
        }
        if (!dup) {
            float gy = 0.0f;
            if (world && !world->sampleGroundHeight(post_xz.x, post_xz.z, 0.5f, gy)) continue;
            post_xz.y = gy;
            traffic_lights_.posts.push_back(TrafficSignalPost{post_xz, group, target_isect});
        }
    }
}

void AITrafficManager::resetOpponentNearPlayer(const Vec3& player_pos, float player_yaw, const PhysWorld* world) {
    race_route_.clear();
    race_length_m_ = race_start_m_ = player_race_dist_m_ = opponent_gap_m_ = 0.0f;
    player_race_pos_ = 1;
    opponent_car_ = Ptr<AIOpponentCar>{};
    if (network_.lanes.empty() || archetypes_.empty()) return;

    if (!duel) return;
    // trace1 crosses unfinished city blocks with no collision surface in the
    // Frunze demo. Use the connected carriageways in roads.rff for the duel.
    float best_error = 12.0f;
    uint32_t first = UINT32_MAX;
    for (uint32_t i = 0; i < network_.lanes.size(); ++i) {
        const auto& l = *network_.lanes[i];
        if (l.is_race_trace || l.next_lane_ids.empty()) continue;
        for (size_t j = 1; j < l.sampled_pts.size(); ++j) {
            const auto& a = l.sampled_pts[j - 1];
            const auto& b = l.sampled_pts[j];
            const float dx = b.x - a.x, dz = b.z - a.z;
            float len = std::hypot(dx, dz);
            if (len < 0.001f || dx * std::sin(player_yaw) + dz * std::cos(player_yaw) < len * 0.65f) continue;
            float t = std::clamp(((player_pos.x - a.x) * dx + (player_pos.z - a.z) * dz) / (len * len), 0.0f, 1.0f);
            float error = std::hypot(a.x + t * dx - player_pos.x, a.z + t * dz - player_pos.z);
            if (error < best_error) {
                best_error = error;
                first = i;
                race_start_m_ = l.cumulative_len[j - 1] + t * len;
            }
        }
    }
    if (first == UINT32_MAX) return;
    uint32_t id = first;
    do {
        const auto& l = *network_.lanes[id];
        if (race_route_.size() >= network_.lanes.size() || l.next_lane_ids.empty()) {
            race_route_.clear();
            return;
        }
        race_route_.push_back({id, race_length_m_});
        race_length_m_ += l.total_length_m;
        id = l.next_lane_ids.front();
    } while (id != first);
    opponent_car_ = Ptr<AIOpponentCar>(new AIOpponentCar());

    // Use TOpponent Preset 0 ('Geo_brabus') if loaded, else default tuned Brabus/Nexia rival
    if (!opponent_presets_.empty()) {
        opponent_car_->preset = opponent_presets_[0];
    } else {
        opponent_car_->preset.geo_entity_name = "Geo_brabus";
    }

    std::string want_id = opponent_car_->preset.geo_entity_name;
    if (want_id.rfind("Geo_", 0) == 0) want_id = want_id.substr(4);
    uint32_t arch_idx = 0;
    for (size_t i = 0; i < archetypes_.size(); ++i) {
        if (archetypes_[i].id == want_id) { arch_idx = static_cast<uint32_t>(i); break; }
    }

    uint32_t best_lane = first;
    float best_dist_on_lane = race_start_m_ + 4.5f;
    while (best_dist_on_lane >= network_.lanes[best_lane]->total_length_m) {
        best_dist_on_lane -= network_.lanes[best_lane]->total_length_m;
        best_lane = network_.lanes[best_lane]->next_lane_ids.front();
    }

    auto& opp = *opponent_car_;
    opp.name = "TOpponent_Brabus";
    opp.archetype_idx = arch_idx;
    opp.lane_idx = best_lane;
    opp.lane_dist_m = best_dist_on_lane;
    opp.lateral_offset_m = 3.1f; // Adjacent right-hand starting grid slot!
    opp.target_lateral_offset_m = 0.0f;
    opp.current_speed_ms = 0.0f;
    opp.desired_speed_ms = 32.0f;
    opp.total_race_dist_m = 4.5f;
    opponent_section_start_m_ = double(opp.total_race_dist_m) - opp.lane_dist_m;
    opp.is_drifting = false;
    opp.active = true;

    player_race_pos_ = 2;
    opponent_gap_m_ = -4.5f;

    Vec3 sp{};
    float curv = 0.0f;
    network_.lanes[best_lane]->evalAtDistance(opp.lane_dist_m, sp, opp.yaw, curv);
    Vec3 rgt{std::cos(opp.yaw), 0.0f, -std::sin(opp.yaw)};
    opp.position.x = sp.x + rgt.x * opp.lateral_offset_m;
    opp.position.z = sp.z + rgt.z * opp.lateral_offset_m;
    float gy = player_pos.y;
    if (world && world->sampleGroundHeight(opp.position.x, opp.position.z, player_pos.y, gy)) {
        opp.position.y = gy;
    } else {
        opp.position.y = player_pos.y - 0.25f;
    }
}

bool AITrafficManager::loadTrafficSettings(const std::vector<uint8_t>& states, const EntityStateSlice& slice) {
    const auto* b=states.data();
    const auto end=slice.end_offset;
    if (slice.state_offsets.empty() || end>states.size()) return false;
    if (slice.name=="TBubble") {
        size_t off=slice.state_offsets.front().second;
        if (off+4>end) return false;
        uint32_t count=rd_u32(b+off);
        off+=4;
        if (count>256) return false;
        std::vector<Entry> list;
        for (uint32_t i=0;i<count;++i) {
            std::string id;
            if (!rd_str(b,end,off,id) || id.empty() || off+4>end) return false;
            float weight=rd_f32(b+off);
            off+=4;
            if (weight>0 && std::isfinite(weight)) list.push_back({id.substr(1),weight});
        }
        std::string roads;
        if (!rd_str(b,end,off,roads) || off+36>end) return false;
        population_=std::move(list);
        population_limit_=std::min(1024u,rd_u32(b+off+8));
        seed_=rd_u32(b+off+16);
        bubble_.radius=rd_f32(b+off);
        bubble_.density=rd_f32(b+off+4);
        bubble_.despawn_radius=rd_f32(b+off+24);
        bubble_.max_spawn_radius=rd_f32(b+off+28);
        bubble_.min_spawn_radius=rd_f32(b+off+32);
        return true;
    }
    for (const auto& entry:slice.state_offsets) {
        size_t off=entry.second;
        std::string geo;
        if (!rd_str(b,end,off,geo) || off+80>end) continue;
        for (auto& arch:archetypes_) {
            if (geo!="Geo_"+arch.id) continue;
            const auto* preset=b+off;
            arch.min_accel=rd_f32(preset+16);
            arch.max_accel=rd_f32(preset+20);
            arch.min_brake=rd_f32(preset+24);
            arch.max_brake=rd_f32(preset+28);
            arch.decision_min=rd_f32(preset+32);
            arch.decision_max=rd_f32(preset+36);
            arch.min_gap=rd_f32(preset+40);
            arch.max_gap=rd_f32(preset+44);
            arch.min_speed_delta=rd_f32(preset+72);
            arch.max_speed_delta=rd_f32(preset+76);
        }
    }
    return true;
}

float AITrafficManager::sampleUnit() {
    // Each half of the 53-bit MT19937 sample is converted to single precision.
    ++samples_;
    const auto hi=traffic_rng_()>>5;
    const auto lo=traffic_rng_()>>6;
    return (float(hi)*67108864.f+float(lo))/9007199254740992.f;
}

uint32_t AITrafficManager::sampleModel() {
    // Match the TBubble order, which can differ from the GEO node order.
    auto weightSum=[&](float threshold,uint32_t& model) {
        float total=0;
        for(const auto& entry:population_) {
            for(uint32_t i=0;i<archetypes_.size();++i) if(archetypes_[i].id==entry.name) {
                total+=entry.weight;
                model=i;
                if(total>=threshold)return total;
                break;
            }
        }
        return total;
    };
    uint32_t model=0;
    const float total=weightSum(std::numeric_limits<float>::max(),model);
    const float u=sampleUnit();
    if(total>0) weightSum(total*u,model);
    else if(!archetypes_.empty())
        model=static_cast<uint32_t>(std::min(archetypes_.size()-1,size_t(u*archetypes_.size())));
    return model;
}

float AITrafficManager::cruiseSpeed(const TrafficArchetype& model,const AILane& lane) {
    const float base=lane.speed_limit_ms*lane.speedFactor();
    return std::max(1.f,base+(model.max_speed_delta+(model.min_speed_delta-model.max_speed_delta)*sampleUnit()));
}

void AITrafficManager::configureDriver(AIAmbientCar& c) {
    const auto& arch=archetypes_[c.archetype_idx];
    c.desired_speed_ms=c.current_speed_ms=c.cruise=cruiseSpeed(arch,*network_.lanes[c.lane_idx]);
    c.accel=arch.max_accel+(arch.min_accel-arch.max_accel)*sampleUnit();
    c.decel=arch.max_brake+(arch.min_brake-arch.max_brake)*sampleUnit();
    c.headway=arch.max_gap+(arch.min_gap-arch.max_gap)*sampleUnit();
    c.elapsed=c.acceleration=c.decision_time=0;
}

void AITrafficManager::spawnInitialTraffic(const Vec3& player_pos,float player_yaw,
                                           const PhysWorld* world,size_t max_cars) {
    buildTrafficLightPosts(world);
    resetOpponentNearPlayer(player_pos,player_yaw,world);
    cars_.clear();
    driver_order_.clear();
    loaded_lanes_.clear();
    traffic_lights_.cycle_time=0;
    traffic_rng_.seed(seed_);
    samples_=0;
    if (network_.lanes.empty() || archetypes_.empty()) return;
    std::vector<uint32_t> lane_ids;
    const auto& road=network_.lanes.front()->road_name;
    for (uint32_t i=0;i<network_.lanes.size();++i) {
        const auto& lane=*network_.lanes[i];
        if (!lane.is_race_trace && lane.road_name==road && !lane.next_lane_ids.empty()) lane_ids.push_back(i);
    }
    if (lane_ids.empty()) return;

    // Models are initially drawn before lane placement and used as a stack.
    std::vector<uint32_t> pool;
    const size_t count=std::min(max_cars,population_limit_);
    for(size_t i=0;i<count;++i) pool.push_back(sampleModel());
    for (size_t attempt=0;!pool.empty() && attempt<count*64;++attempt) {
        auto driver=placeDriver(pool.back(),lane_ids,player_pos.y,world);
        if (!driver) continue;
        pool.pop_back();
        cars_.push_back(driver);
    }
    for(size_t i=cars_.size();i>0;--i)driver_order_.push_back(i-1);
}

Ptr<AIAmbientCar> AITrafficManager::placeDriver(uint32_t model, const std::vector<uint32_t>& lane_ids,
                                                float height, const PhysWorld* world) {
    const uint32_t lane_id=lane_ids[std::min(size_t(sampleUnit()*lane_ids.size()),lane_ids.size()-1)];
    const auto& lane=*network_.lanes[lane_id];
    const float distance=lane.total_length_m*sampleUnit();
    const auto& arch=archetypes_[model];
    bool blocked=false;
    for (const auto& other:cars_) {
        if (!other->active || other->lane_idx!=lane_id) continue;
        const float length=arch.half_length+archetypes_[other->archetype_idx].half_length;
        if (std::abs(other->lane_dist_m-distance)<length+8.f) { blocked=true; break; }
    }
    if (blocked) return {};
    Ptr<AIAmbientCar> c(new AIAmbientCar());
    c->ground_offset=archetypes_[model].ground_offset;
    c->archetype_idx=model;
    c->lane_idx=lane_id;
    c->lane_dist_m=distance;
    configureDriver(*c);
    c->active=true;
    float curvature;
    lane.evalAtDistance(distance,c->position,c->yaw,curvature);
    c->position.y=.3f;
    if (world && world->sampleGroundHeight(c->position.x,c->position.z,height,c->position.y))
        c->position.y+=.001f+c->ground_offset;
    c->segment_start=c->segment_end=c->position;
    c->start_yaw=c->end_yaw=c->yaw;
    c->rigid.mass=1000.f;
    c->rigid.inertia={1000,1000,1000};
    return c;
}

void AITrafficManager::streamRoads(const Car& player,const PhysWorld* world) {
    using namespace dynamics;
    // The traffic volume follows row three of the inverse camera matrix.
    // The scale and reflection of an in-car locator are significant here.
    const auto& cam=player.camera;
    const Vec3 a=cross(cam.up,cam.forward);
    const float det=dot(cam.right,a);
    const Vec3 inverseZ=std::abs(det)>1.e-7f ?
        Vec3{a.z,cross(cam.forward,cam.right).z,cross(cam.right,cam.up).z}*(1.f/det) :
        cam.forward;
    const Vec3 center=cam.eye+inverseZ*(.5f*bubble_.radius);
    loaded_lanes_.resize(network_.lanes.size());
    std::vector<uint32_t> entering;
    for (uint32_t i=0;i<network_.lanes.size();++i) {
        const auto& lane=*network_.lanes[i];
        if(lane.is_race_trace)continue;
        const Vec3 delta=lane.road_center-center;
        const float radius=lane.road_radius+bubble_.radius;
        const bool active=lane.road_radius<=0 || dot(delta,delta)<radius*radius;
        if(active && !loaded_lanes_[i] && !lane.next_lane_ids.empty())entering.push_back(i);
        loaded_lanes_[i]=active;
    }
    // A car returned to the free pool cannot resume its old path when the
    // road re-enters view. Reassign the model with a fresh lane, distance,
    // speed and driver parameters. This also clears its rigid body state.
    for(auto& car:cars_) {
        if(!loaded_lanes_[car->lane_idx])car->active=car->near_camera=false;
    }
    for (size_t first=0;first<entering.size();) {
        size_t end=first;
        float metres=0, occupied=0;
        const auto& road=network_.lanes[entering[first]]->road_name;
        while(end<entering.size() && network_.lanes[entering[end]]->road_name==road)
            metres+=network_.lanes[entering[end++]]->total_length_m;
        const std::vector<uint32_t> lanes(entering.begin()+first,entering.begin()+end);
        first=end;
        for(auto& car:cars_) {
            if(car->active)continue;
            if(occupied>=metres*bubble_.density)break;
            for(int attempt=0;attempt<64;++attempt) {
                auto driver=placeDriver(car->archetype_idx,lanes,player.position.y,world);
                if(!driver)continue;
                car=driver;
                occupied+=2*archetypes_[car->archetype_idx].half_length;
                break;
            }
        }
    }
}

void AITrafficManager::updatePlayerProgress(const Vec3& pos) {
    // Unwrap a local projection around the previous arc length. The outbound
    // and return lanes are only a few metres apart, but a long way apart on
    // the race route. A global nearest-point query would award phantom laps.
    const float prev = race_start_m_ + player_race_dist_m_;
    constexpr float window = 20.0f;
    float best_sq = 12.0f * 12.0f;
    float change = 0.0f;
    for (const auto& section : race_route_) {
        const auto& lane = *network_.lanes[section.lane];
        const float delta = std::remainder(section.start - prev, race_length_m_);
        if (delta > window || delta + lane.total_length_m < -window) continue;
        for (size_t j = 1; j < lane.sampled_pts.size(); ++j) {
            if (delta + lane.cumulative_len[j] < -window) continue;
            if (delta + lane.cumulative_len[j - 1] > window) break;
            const auto& a = lane.sampled_pts[j - 1];
            const auto& b = lane.sampled_pts[j];
            const float dx = b.x - a.x, dz = b.z - a.z;
            float t = std::clamp(((pos.x - a.x) * dx + (pos.z - a.z) * dz) /
                                 std::max(1e-8f, dx * dx + dz * dz), 0.0f, 1.0f);
            float ds = delta + lane.cumulative_len[j - 1] +
                       t * (lane.cumulative_len[j] - lane.cumulative_len[j - 1]);
            if (std::abs(ds) > window) continue;
            float ex = a.x + dx * t - pos.x, ez = a.z + dz * t - pos.z;
            float error = ex * ex + ez * ez;
            if (error < best_sq) {
                best_sq = error;
                change = ds;
            }
        }
    }
    player_race_dist_m_ += change;
}

void AITrafficManager::updateOpponent(float dt, Car* player_car, const PhysWorld* world) {
    if (!opponent_car_ || !opponent_car_->active || network_.lanes.empty() || archetypes_.empty()) return;

    auto& opp = *opponent_car_;
    const auto& arch = archetypes_[opp.archetype_idx % archetypes_.size()];
    auto* lane = network_.lanes[opp.lane_idx].get();
    if (player_car) updatePlayerProgress(player_car->position);

    const float base_race_spd = 33.5f;

    // Rubber-banding duel logic using TOpponent catchup_aggression
    float dist_diff = player_race_dist_m_ - opp.total_race_dist_m;
    float rubber = std::clamp(dist_diff * 0.12f * opp.preset.catchup_aggression, -5.5f, 7.5f);
    float target_spd = bendSpeed(network_, *lane, opp.lane_dist_m, base_race_spd + rubber,
                                 opp.preset.corner_lat_g * 9.81f, opp.preset.brake_max * 0.8f);

    // Dynamic overtaking swerve around slower ambient traffic cars!
    Vec3 fwd{std::sin(opp.yaw), 0.0f, std::cos(opp.yaw)};
    Vec3 rgt{std::cos(opp.yaw), 0.0f, -std::sin(opp.yaw)};
    bool blocked_center = false, blocked_left = false, blocked_right = false;
    auto checkPass = [&](const Vec3& pos) {
        float dx = pos.x - opp.position.x;
        float dz = pos.z - opp.position.z;
        float ahead = dx * fwd.x + dz * fwd.z;
        float lat   = dx * rgt.x + dz * rgt.z + opp.lateral_offset_m;
        if (ahead > -5.0f && ahead < 35.0f) {
            if (std::abs(lat) < 2.1f) blocked_center = true;
            if (lat < -0.5f && lat > -4.8f) blocked_left = true;
            if (lat >  0.5f && lat <  4.8f) blocked_right = true;
        }
    };
    for (const auto& tc : cars_) {
        if (tc && tc->active) checkPass(tc->position);
    }
    if (player_car) checkPass(player_car->position);
    if (target_spd < 12.0f) {
        opp.target_lateral_offset_m = 0.0f; // stay on the turn rather than cutting across it
    } else if (blocked_center) {
        const float pass_offset = std::min(3.0f, opp.preset.overtake_offset_m * 1.25f);
        if (!blocked_right && (opp.lateral_offset_m > 0.5f || blocked_left)) opp.target_lateral_offset_m = pass_offset;
        else if (!blocked_left) opp.target_lateral_offset_m = -pass_offset;
        else target_spd = std::min(target_spd, 16.0f);
    } else {
        opp.target_lateral_offset_m *= std::max(0.0f, 1.0f - dt * 1.5f);
    }

    opp.lateral_offset_m += std::clamp(opp.target_lateral_offset_m - opp.lateral_offset_m, -3.8f * dt, 3.8f * dt);

    float rate = (target_spd >= opp.current_speed_ms) ? opp.preset.accel_max : opp.preset.brake_max;
    opp.current_speed_ms += std::clamp(target_spd - opp.current_speed_ms, -rate * dt, rate * dt);
    opp.current_speed_ms = std::max(0.0f, opp.current_speed_ms);

    float step_m = opp.current_speed_ms * dt;
    opp.lane_dist_m += step_m;

    while (opp.lane_dist_m >= lane->total_length_m) {
        opponent_section_start_m_ += lane->total_length_m;
        opp.lane_dist_m -= lane->total_length_m;
        opp.lane_idx = lane->next_lane_ids.front();
        lane = network_.lanes[opp.lane_idx].get();
    }

    Vec3 sp{};
    float curv = 0.0f;
    // Anchor displayed distance to the same section coordinate as the car.
    // Accumulating tiny frame steps in a float drifts by metres after a lap.
    opp.total_race_dist_m = static_cast<float>(opponent_section_start_m_ + opp.lane_dist_m);
    lane->evalAtDistance(opp.lane_dist_m, sp, opp.yaw, curv);
    Vec3 new_rgt{std::cos(opp.yaw), 0.0f, -std::sin(opp.yaw)};
    opp.position.x = sp.x + new_rgt.x * opp.lateral_offset_m;
    opp.position.z = sp.z + new_rgt.z * opp.lateral_offset_m;

    opp.steer_angle = std::clamp(curv * 3.0f, -0.48f, 0.48f);
    opp.wheel_spin += (opp.current_speed_ms / std::max(0.20f, arch.wheel_radius)) * dt;
    float lat_acc = opp.current_speed_ms * opp.current_speed_ms * curv;
    opp.roll += (std::clamp(lat_acc * 0.009f, -0.10f, 0.10f) - opp.roll) * std::min(1.0f, dt * 8.0f);
    opp.is_drifting = (opp.current_speed_ms > 16.0f && std::abs(lat_acc) > 5.8f);

    opp.velocity = {std::sin(opp.yaw) * opp.current_speed_ms, 0.0f, std::cos(opp.yaw) * opp.current_speed_ms};

    if (world) {
        float gy = opp.position.y;
        if (world->sampleGroundHeight(opp.position.x, opp.position.z, opp.position.y + 0.5f, gy)) {
            opp.position.y += (gy - opp.position.y) * std::min(1.0f, dt * 18.0f);
        }
    }

    if (player_car) {
        if (player_car->collideWithTrafficCar(
                {opp.position.x, opp.position.y + 0.55f, opp.position.z},
                opp.yaw, arch.half_width, arch.half_length, opp.velocity)) {
            opp.current_speed_ms *= 0.65f;
        }
        // Compute signed gap along race direction (+ = player ahead P1, - = Brabus ahead P2)
        opponent_gap_m_ = player_race_dist_m_ - opp.total_race_dist_m;
        player_race_pos_ = (opponent_gap_m_ >= 0.0f) ? 1 : 2;
    }
}

static Quat unitHeading(float y,float w) {
    const float k=1.f/std::sqrt(y*y+w*w);
    return {0,y*k,0,w*k};
}

// The standard route pose is built from a view matrix and its rigid inverse.
// Preserve both transforms. The small rounding difference in the translation
// affects which fixed step first makes contact at the bumper.
static Quat routeTransform(Vec3& pos,Vec3 direction) {
    using namespace dynamics;
    const Vec3 f=unit(direction), r{f.z,0,-f.x};
    const Vec3 view{dot(r,pos),pos.y,dot(f,pos)};
    pos=r*view.x+Vec3{0,view.y,0}+f*view.z;
    // Matrix-to-quaternion conversion normalizes the axes again.
    const Vec3 axis=unit(f);
    const float trace=1.f+axis.z+axis.z;
    if(trace>0) {
        const float k=std::sqrt(trace+1.f);
        return unitHeading((axis.x+axis.x)*(.5f/k),.5f*k);
    }
    const float k=std::sqrt(1.f-axis.z-axis.z+1.f);
    return unitHeading(.5f*k,(axis.x+axis.x)*(.5f/k));
}

static void interpolateDriver(AIAmbientCar& c,float t) {
    using namespace dynamics;
    c.position=c.segment_start*(1.f-t)+c.segment_end*t;
    c.yaw=c.start_yaw+t*std::remainder(c.end_yaw-c.start_yaw,6.28318530718f);
    c.velocity=c.initial_velocity*(1.f-t)+c.target_velocity*t;
    const auto& a=c.start_rotation;
    const auto& b=c.end_rotation;
    const float u=a.y*b.y+a.w*b.w<0 ? -t : t;
    const auto q=unitHeading((1.f-t)*a.y+u*b.y,(1.f-t)*a.w+u*b.w);
    c.rotation=unitHeading(q.y,q.w);
}

// The two outside feelers start at the bumper corners. Project all three
// into the player's body frame so pitch and roll affect what the driver sees.
static float bumperClearance(const Car& player,Vec3 start,Vec3 forward,
                             const TrafficArchetype& model,float range) {
    using namespace dynamics;
    const auto& body=player.chassisBody();
    const auto d=body.position-start;
    if(dot(d,d)>(range+6.f)*(range+6.f))return range;
    const Vec3 right{forward.z,0,-forward.x};
    const auto half=player.model.chassis.hull.half;
    const auto dir=body.local(forward);
    const auto origin=start+forward*model.half_length+Vec3{0,1,0};
    for(float side:{0.f,-model.half_width,model.half_width}) {
        const auto p=body.local(origin+right*side-body.position)-player.model.chassis.hull.origin;
        float enter=0.f,leave=range;
        auto slab=[&](float x,float v,float extent) {
            if(std::abs(v)<1.e-7f)return std::abs(x)<=extent;
            float a=(-extent-x)/v, b=(extent-x)/v;
            if(a>b)std::swap(a,b);
            enter=std::max(enter,a);
            leave=std::min(leave,b);
            return enter<=leave;
        };
        if(slab(p.x,dir.x,half.x) && slab(p.y,dir.y,half.y) && slab(p.z,dir.z,half.z))
            range=std::min(range,enter);
    }
    return range;
}

void AITrafficManager::update(float dt, Car* player_car, const PhysWorld* world) {
    if (network_.lanes.empty() || archetypes_.empty()) return;
    if (!(dt > 0.0f)) return;
    using namespace dynamics;
    dt=std::min(dt,1.f);
    traffic_lights_.cycle_time=std::fmod(traffic_lights_.cycle_time+dt,AITrafficLightSet::CYCLE_PERIOD);
    updateOpponent(std::min(dt,.05f),player_car,world);
    if (player_car && bubble_.radius>0)streamRoads(*player_car,world);
    // Advance the distant cars before computing the interpolation targets
    // of nearby ones. Their decision clocks share the same random stream.
    std::vector<size_t> recycled;
    auto updateDriver=[&](size_t index, bool physics) {
        auto& c=*cars_[index];
        const auto& arch=archetypes_[c.archetype_idx];
        auto* lane=network_.lanes[c.lane_idx].get();
        // A near car already has a solved pose for this presentation.
        // On leaving the interpolation region it rejoins coarse updates
        // on the next frame, without a second advance at the boundary.
        if(physics && player_car &&
           length(c.segment_end-player_car->camera.eye)>=bubble_.min_spawn_radius) {
            c.near_camera=false;
            return;
        }
        const float span=player_car ? player_car->nextInterval(dt) : dt;
        auto advance=[&](float interval) {
            c.segment_start=c.position;
            c.start_yaw=c.yaw;
            c.start_rotation=c.rotation;
            c.start_speed=c.current_speed_ms;
            c.initial_velocity=c.target_velocity;
            const Vec3 forward{std::sin(c.start_yaw),0,std::cos(c.start_yaw)};
            float free=1.e6f;
            float leadSpeed=-1;
            if(lane->stop_light_group>=0 &&
               traffic_lights_.shouldStop(lane->stop_light_group,lane->stop_isect_idx))
                free=lane->total_length_m-c.lane_dist_m-arch.half_length;
            for(const auto& other:cars_) {
                if(!other->active || other->lane_idx!=c.lane_idx || other.get()==&c)continue;
                const float along=other->lane_dist_m-c.lane_dist_m;
                const float gap=along-arch.half_length-archetypes_[other->archetype_idx].half_length;
                if(along>0 && gap<free && (gap<=c.headway || other->current_speed_ms<c.current_speed_ms)) {
                    free=gap;
                    leadSpeed=other->current_speed_ms;
                }
            }
            const float braking=std::max(.1f,-c.decel);
            const float prior=c.current_speed_ms;
            const float range=2*c.headway+prior*prior/(2*braking);
            if(player_car) {
                const float obstacle=bumperClearance(*player_car,c.segment_end,forward,arch,range);
                if(obstacle<range && obstacle<free) {free=obstacle;leadSpeed=-1;}
            }
            // Advance with the previously chosen acceleration. The new
            // obstacle reading controls the following time interval.
            const float travel=prior*interval+c.acceleration*interval*interval*.5f;
            if(c.acceleration!=0.f) {
                c.current_speed_ms=std::sqrt(std::max(0.f,prior*prior+2*c.acceleration*travel));
                if(c.desired_speed_ms>=0 && (c.current_speed_ms-c.desired_speed_ms)*c.acceleration>=0)
                    c.acceleration=0;
            }
            c.lane_dist_m+=travel;
            while(c.lane_dist_m>=lane->total_length_m) {
                if(lane->next_lane_ids.empty()) {
                    c.lane_dist_m=lane->total_length_m;
                    c.current_speed_ms=c.acceleration=0;
                    break;
                }
                // Outside the active area the pool recycles a vehicle into
                // an inbound strip of this road, with a new driver preset.
                std::vector<uint32_t> inbound;
                if(player_car && !lane->is_race_trace && !loaded_lanes_.empty() &&
                   !loaded_lanes_[lane->next_lane_ids.front()]) {
                    for(uint32_t id=0;id<network_.lanes.size();++id) {
                        const auto& candidate=*network_.lanes[id];
                        if(candidate.road_name==lane->road_name && !candidate.is_race_trace &&
                           (candidate.strip<lane->strips_per_direction)!=(lane->strip<lane->strips_per_direction))
                            inbound.push_back(id);
                    }
                }
                if(!inbound.empty()) {
                    c.lane_idx=inbound[std::min(size_t(sampleUnit()*inbound.size()),inbound.size()-1)];
                    lane=network_.lanes[c.lane_idx].get();
                    c.lane_dist_m=0;
                    configureDriver(c);
                    // On return the model draw follows the four driver
                    // parameters. This can change the vehicle and its hull.
                    c.archetype_idx=sampleModel();
                    c.wheel_spin=c.steer_angle=0;
                    recycled.push_back(index);
                    return;
                }
                c.lane_dist_m-=lane->total_length_m;
                c.lane_idx=lane->next_lane_ids.front();
                lane=network_.lanes[c.lane_idx].get();
                c.cruise=cruiseSpeed(arch,*lane);
            }
            auto newDecision=[&]() {
                c.decision_time=arch.decision_max+(arch.decision_min-arch.decision_max)*sampleUnit();
                c.elapsed=0;
            };
            c.elapsed+=dt;
            if(free<range) {
                if(leadSpeed>=0) {
                    c.desired_speed_ms=leadSpeed;
                    c.acceleration=c.decel;
                } else {
                    c.acceleration=free<2*c.headway ? c.decel :
                        std::max(c.decel,-prior*prior/(2*(free-c.headway)));
                    c.desired_speed_ms=-1;
                    // Sample the maneuver choice before drawing a new delay.
                    sampleUnit();
                    newDecision();
                }
            } else if(c.elapsed>c.decision_time) {
                newDecision();
                if(c.current_speed_ms<c.cruise) {
                    c.desired_speed_ms=c.cruise;
                    c.acceleration=c.accel;
                }
            }
            float curvature;
            Vec3 tangent{};
            lane->evalAtDistance(c.lane_dist_m,c.segment_end,c.end_yaw,curvature,&tangent);
            if(dot(tangent,tangent)<.5f)tangent={std::sin(c.end_yaw),0,std::cos(c.end_yaw)};
            c.rotation=c.end_rotation=routeTransform(c.segment_end,tangent);
            c.segment_end.y=.3f;
            if(world && world->sampleGroundHeight(c.segment_end.x,c.segment_end.z,
                c.segment_start.y+.5f,c.segment_end.y)) c.segment_end.y+=.001f+c.ground_offset;
            // The wheel node only advances on the close, physical pass.
            if(physics) {
                c.steer_angle=std::clamp(curvature*arch.wheelbase,-.45f,.45f);
                c.wheel_spin+=travel/std::max(.15f,arch.wheel_radius);
            }
            c.target_velocity=tangent*c.current_speed_ms;
            c.position=c.segment_end;
            c.yaw=c.end_yaw;
        };
        advance(physics ? span : dt);
        if(!physics) {
            c.near_camera=player_car &&
                length(c.segment_end-player_car->camera.eye)<bubble_.min_spawn_radius;
            if(!c.near_camera)c.velocity=c.target_velocity;
        }
    };
    for(bool physics:{false,true}) {
        for(size_t index:driver_order_) {
            auto& car=*cars_[index];
            if(car.active && !car.dynamic && car.near_camera==physics)
                updateDriver(index,physics);
        }
    }
    // Recycled drivers join after the existing ones. Keep stable pool
    // indices for collision bodies and reorder just the update list.
    for(size_t index:recycled) {
        auto it=std::find(driver_order_.begin(),driver_order_.end(),index);
        if(it!=driver_order_.end())std::rotate(it,it+1,driver_order_.end());
    }
    // A hit hands the driver to the physics island. Render the transform
    // published by this update, before the next group of 5 ms contacts.
    for(auto& car:cars_) if(car->active)car->driver_pose=car->simulationPose();
}

int AITrafficManager::addContacts(dynamics::Island& island,dynamics::Body* bodies,Car& player,
                                  const PhysWorld& world,float h,float fraction,const PhysicsEvents& notify) {
    using namespace dynamics;
    int count=5;
    for(auto& ptr:cars_) {
        auto& c=*ptr;
        c.island_id=-1;
        if(!c.active)continue;
        const auto& arch=archetypes_[c.archetype_idx];
        auto& b=c.rigid;
        if(!c.dynamic) {
            if(c.near_camera && fraction<1.f) {
                const float blend=std::clamp(fraction,0.f,1.f);
                interpolateDriver(c,blend);
            }
            const auto v=c.position-bodies[0].position;
            if(dot(v,v)>100.f)continue;
            b.position=c.position;
            b.setRotation(c.rotation);
            b.velocity=c.velocity;
        } else {
            c.position=b.position;
            c.velocity=b.velocity;
            c.yaw=std::atan2(b.forward.x,b.forward.z);
            c.pitch=-std::asin(std::clamp(b.forward.y,-1.f,1.f));
            c.roll=std::atan2(b.right.y,b.up.y);
        }
        const Vec3 half{arch.half_width,arch.half_height,arch.half_length};
        WallContact pair[4];
        const int hits=vehicleContacts(bodies[0],player.model.chassis.hull.origin,player.model.chassis.hull.half,
                                         b,arch.center,half,pair,4);
        if(!c.dynamic && !hits)continue;
        if(count==Island::maxBodies)continue;
        const int index=count++;
        c.island_id=index;
        bodies[index]=b;
        for(int i=0;i<hits;++i) {
            const auto& p=pair[i];
            const float impact=island.contact(bodies,0,index,p.point,p.normal,p.penetration,h);
            notify.contact(0,index,p,impact);
            player.impactSound(bodies[0].velocity-b.velocity,p.normal);
            if(impact>1.8f && player.collision_cooldown<=0) {
                player.collision_impact_speed=std::max(impact,player.collision_impact_speed);
                player.collision_cooldown=.22f;
            }
        }
        if(c.dynamic) {
            WallContact points[6];
            const CollisionBasis basis(b.orientation);
            const int hitsGround=world.hullContacts(b.position+basis.rotate(arch.center),
                basis.right,basis.up,basis.forward,half,points,6);
            for(int i=0;i<hitsGround;++i) {
                const auto& p=points[i];
                const float speed=island.contact(bodies,index,-1,p.point,p.normal,p.penetration,h);
                notify.contact(index,-1,p,speed);
            }
        }
        c.dynamic=true;
    }
    return count;
}

void AITrafficManager::finishStep(const dynamics::Body* bodies,float fraction) {
    using namespace dynamics;
    const float blend=std::clamp(fraction,0.f,1.f);
    for(auto& ptr:cars_) {
        auto& c=*ptr;
        if(c.island_id>=0) {
            const auto& b=bodies[c.island_id];
            c.rigid=b;
            c.position=b.position;
            c.velocity=b.velocity;
            c.yaw=std::atan2(b.forward.x,b.forward.z);
            c.pitch=-std::asin(std::clamp(b.forward.y,-1.f,1.f));
            c.roll=std::atan2(b.right.y,b.up.y);
        } else if(c.near_camera && !c.dynamic) {
            interpolateDriver(c,blend);
        }
    }
}

void AITrafficManager::gatherTrafficLightVisuals(const Vec3& cam_pos,
                                                 std::vector<TrafficLightLampVisual>& out_lamps) const {
    out_lamps.clear();
    bool blink_on = (std::fmod(traffic_lights_.cycle_time * 3.0f, 1.0f) < 0.55f);

    for (const auto& p : traffic_lights_.posts) {
        float dx = p.base_pos.x - cam_pos.x;
        float dz = p.base_pos.z - cam_pos.z;
        if (dx * dx + dz * dz > 380.0f * 380.0f) continue;

        auto st = traffic_lights_.stateForGroup(p.phase_group, p.isect_idx);
        if (st == AITrafficLightSet::SignalState::Red || st == AITrafficLightSet::SignalState::RedYellow) {
            out_lamps.push_back(TrafficLightLampVisual{
                {p.base_pos.x, p.base_pos.y + 4.05f, p.base_pos.z}, 0xFFFF2418u, 0.34f});
        }
        if (st == AITrafficLightSet::SignalState::Yellow || st == AITrafficLightSet::SignalState::RedYellow) {
            out_lamps.push_back(TrafficLightLampVisual{
                {p.base_pos.x, p.base_pos.y + 3.68f, p.base_pos.z}, 0xFFFFCC18u, 0.32f});
        }
        if (st == AITrafficLightSet::SignalState::Green ||
            (st == AITrafficLightSet::SignalState::GreenBlink && blink_on)) {
            out_lamps.push_back(TrafficLightLampVisual{
                {p.base_pos.x, p.base_pos.y + 3.32f, p.base_pos.z}, 0xFF1EFF58u, 0.34f});
        }
    }
}

void AITrafficManager::render(RenderD3D9& renderer) const {
    if (!renderer.hasDevice() || archetypes_.empty()) return;

    auto drawVehicle = [&](const AIAmbientCar& c) {
        const auto& arch = archetypes_[c.archetype_idx % archetypes_.size()];
        if (arch.body_mesh) {
            renderer.renderDynamicMesh(arch.body_mesh.get(), c.chassisWorldMatrix(arch));
        }
        for (int w = 0; w < 4; ++w) {
            for (const auto& wp : arch.wheel_parts[w]) {
                if (wp.mesh) {
                    renderer.renderDynamicMesh(wp.mesh.get(), c.wheelWorldMatrix(arch, w, wp.local_mat));
                }
            }
        }
    };

    if (opponent_car_ && opponent_car_->active) {
        drawVehicle(*opponent_car_);
    }
    for (const auto& c : cars_) {
        if (c && c->active) drawVehicle(*c);
    }
}

} // namespace artyshock
