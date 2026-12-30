#pragma once

#include "Types.hpp"
#include <cstdint>
#include <string>
#include <vector>
#include <unordered_map>

namespace artyshock {

/// Tagged variant value reconstructed from 0x004a44d0 (ParamNode::read).
/// Tags 1..9 correspond directly to the jump table at 0x004a4734.
struct ParamValue {
    enum class Tag : uint8_t {
        None   = 0,
        UInt8  = 1,
        UInt32 = 2,
        Float  = 3,
        String = 4,
        Name   = 5,
        ObjRef = 6,
        Mat4   = 7,
        Vec3   = 8,
        Quat   = 9,
    };

    Tag tag = Tag::None;
    uint8_t u8_val = 0;
    uint32_t u32_val = 0;
    float f32_val = 0.0f;
    std::string str_val;
    Mat4 mat4_val;
    Vec3 vec3_val;
    Quat quat_val;

    static bool readFromBuffer(const uint8_t* buf, size_t len, size_t& pos, ParamValue& out);
};

struct ParsedParamBranch {
    std::string name;
    std::unordered_map<std::string, std::vector<ParamValue>> attrs;
    std::vector<ParsedParamBranch> children;

    const ParsedParamBranch* child(const std::string& n) const {
        for (const auto& c : children) if (c.name == n) return &c;
        return nullptr;
    }
    float getFloat(const std::string& k, float def_val) const {
        auto it = attrs.find(k);
        if (it == attrs.end() || it->second.empty()) return def_val;
        const auto& v = it->second[0];
        if (v.tag == ParamValue::Tag::Float) return v.f32_val;
        if (v.tag == ParamValue::Tag::UInt32) return static_cast<float>(v.u32_val);
        if (v.tag == ParamValue::Tag::UInt8) return static_cast<float>(v.u8_val);
        return def_val;
    }
};

bool parseParamBranchBody(const uint8_t* buf, size_t end_pos, size_t& pos,
                          const std::string& key, uint32_t raw_cnt,
                          ParsedParamBranch& out, int depth);

struct InputBinding {
    std::string action;
    float scale = 1.0f;
    std::string device_control;
    int32_t param_a = 0;
    int32_t param_b = 0;
};

struct InputDeviceSection {
    std::string device_name;
    std::vector<InputBinding> bindings;
};

/// Parses settings.bin (DirectInput / keyboard / joystick bindings).
bool parseSettingsBin(const std::vector<uint8_t>& data,
                      std::vector<InputDeviceSection>& out_sections);

} // namespace artyshock
