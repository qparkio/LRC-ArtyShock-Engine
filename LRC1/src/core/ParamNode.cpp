#include "ParamNode.hpp"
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
    std::memcpy(&f, &u, sizeof(f));
    return f;
}

} // namespace

bool parseParamBranchBody(const uint8_t* buf, size_t end_pos, size_t& pos,
                          const std::string& key, uint32_t raw_cnt,
                          ParsedParamBranch& out, int depth) {
    if (depth > 16) return false;
    out = ParsedParamBranch{};
    out.name = key;
    uint32_t n_items = raw_cnt & 0x0FFFFFFFu;
    if (n_items > 512) return false;

    std::vector<std::pair<std::string, uint32_t>> sub_headers;
    for (uint32_t i = 0; i < n_items; ++i) {
        if (pos >= end_pos) return false;
        uint8_t kl = buf[pos++];
        if (pos + kl + 4 > end_pos) return false;
        std::string ckey(reinterpret_cast<const char*>(buf + pos), kl);
        pos += kl;
        uint32_t ccnt = rd_u32(buf + pos);
        pos += 4;

        if ((ccnt & 0x10000000u) != 0) {
            sub_headers.emplace_back(std::move(ckey), ccnt);
        } else {
            if (ccnt > 256) return false;
            std::vector<ParamValue> vals(ccnt);
            for (uint32_t v = 0; v < ccnt; ++v) {
                if (!ParamValue::readFromBuffer(buf, end_pos, pos, vals[v])) return false;
            }
            out.attrs[ckey] = std::move(vals);
        }
    }

    out.children.resize(sub_headers.size());
    for (size_t s = 0; s < sub_headers.size(); ++s) {
        if (!parseParamBranchBody(buf, end_pos, pos, sub_headers[s].first,
                                  sub_headers[s].second, out.children[s], depth + 1)) {
            return false;
        }
    }
    return true;
}

// Reconstructed from LadaRacing.exe @ 0x004a44d0
bool ParamValue::readFromBuffer(const uint8_t* buf, size_t len, size_t& pos, ParamValue& out) {
    if (pos >= len) return false;
    uint8_t raw_tag = buf[pos++];
    out = ParamValue{};
    out.tag = static_cast<Tag>(raw_tag);

    switch (out.tag) {
    case Tag::UInt8:
        if (pos + 1 > len) return false;
        out.u8_val = buf[pos++];
        return true;

    case Tag::UInt32:
        if (pos + 4 > len) return false;
        out.u32_val = rd_u32(buf + pos);
        pos += 4;
        return true;

    case Tag::Float:
        if (pos + 4 > len) return false;
        out.f32_val = rd_f32(buf + pos);
        pos += 4;
        return true;

    case Tag::String:
    case Tag::Name: {
        // 0x00402ad0 / 0x004a4470: 1-byte length prefix + ASCII payload
        if (pos >= len) return false;
        uint8_t slen = buf[pos++];
        if (pos + slen > len) return false;
        out.str_val.assign(reinterpret_cast<const char*>(buf + pos), slen);
        pos += slen;
        if (out.tag == Tag::Name) {
            NamePool::instance().intern(out.str_val);
        }
        return true;
    }

    case Tag::ObjRef:
        // 0x0040f750: serialized reference handle
        if (pos + 4 > len) return false;
        out.u32_val = rd_u32(buf + pos);
        pos += 4;
        return true;

    case Tag::Mat4:
        // 0x004a469b: 0x40 bytes = 16 floats
        if (pos + 64 > len) return false;
        for (int i = 0; i < 16; ++i) {
            out.mat4_val.m[i] = rd_f32(buf + pos + i * 4);
        }
        pos += 64;
        return true;

    case Tag::Vec3:
        // 0x004a2b80: 3 floats
        if (pos + 12 > len) return false;
        out.vec3_val.x = rd_f32(buf + pos + 0);
        out.vec3_val.y = rd_f32(buf + pos + 4);
        out.vec3_val.z = rd_f32(buf + pos + 8);
        pos += 12;
        return true;

    case Tag::Quat:
        // 0x004a4270: reads (+4, +8, +0xc, +0) -> x, y, z, w
        if (pos + 16 > len) return false;
        out.quat_val.x = rd_f32(buf + pos + 0);
        out.quat_val.y = rd_f32(buf + pos + 4);
        out.quat_val.z = rd_f32(buf + pos + 8);
        out.quat_val.w = rd_f32(buf + pos + 12);
        pos += 16;
        return true;

    default:
        return false;
    }
}

bool parseSettingsBin(const std::vector<uint8_t>& data,
                      std::vector<InputDeviceSection>& out_sections) {
    out_sections.clear();
    if (data.size() < 4) return false;
    size_t pos = 0;
    uint32_t section_count = rd_u32(data.data() + pos);
    pos += 4;
    if (section_count > 64) return false;

    for (uint32_t s = 0; s < section_count; ++s) {
        if (pos >= data.size()) return false;
        uint8_t dev_len = data[pos++];
        if (pos + dev_len + 4 > data.size()) return false;
        InputDeviceSection sec;
        sec.device_name.assign(reinterpret_cast<const char*>(data.data() + pos), dev_len);
        pos += dev_len;
        uint32_t bind_count = rd_u32(data.data() + pos);
        pos += 4;
        if (bind_count > 256) return false;

        for (uint32_t b = 0; b < bind_count; ++b) {
            if (pos >= data.size()) return false;
            uint8_t act_len = data[pos++];
            if (pos + act_len + 4 > data.size()) return false;
            InputBinding bind;
            bind.action.assign(reinterpret_cast<const char*>(data.data() + pos), act_len);
            pos += act_len;
            uint32_t val_count = rd_u32(data.data() + pos);
            pos += 4;
            for (uint32_t v = 0; v < val_count; ++v) {
                ParamValue pv;
                if (!ParamValue::readFromBuffer(data.data(), data.size(), pos, pv)) return false;
                if (v == 0 && pv.tag == ParamValue::Tag::Float) bind.scale = pv.f32_val;
                else if (v == 0 && pv.tag == ParamValue::Tag::UInt32) bind.param_a = static_cast<int32_t>(pv.u32_val);
                else if (v == 1 && (pv.tag == ParamValue::Tag::String || pv.tag == ParamValue::Tag::Name))
                    bind.device_control = pv.str_val;
                else if (v == 2 && pv.tag == ParamValue::Tag::UInt32)
                    bind.param_a = static_cast<int32_t>(pv.u32_val);
                else if (v == 3 && pv.tag == ParamValue::Tag::UInt32)
                    bind.param_b = static_cast<int32_t>(pv.u32_val);
            }
            sec.bindings.push_back(std::move(bind));
        }
        out_sections.push_back(std::move(sec));
    }
    return true;
}

} // namespace artyshock
