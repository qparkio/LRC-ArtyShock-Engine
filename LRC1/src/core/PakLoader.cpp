#include <cmath>
#include "PakLoader.hpp"
#include "../../tools/pak_unpacker/inflate.hpp"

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

float rd_f32(const uint8_t* p) {
    uint32_t u = rd_u32(p);
    float f = 0.0f;
    std::memcpy(&f, &u, sizeof(f));
    return f;
}

} // namespace

// Reconstructed from ResPack::load (0x004bb620) and dispatchResource (0x004bac80)
bool ResPack::loadFromFile(const std::filesystem::path& pak_path, std::string* err) {
    std::ifstream ifs(pak_path, std::ios::binary | std::ios::ate);
    if (!ifs) {
        if (err) *err = "Cannot open pak: " + pak_path.string();
        return false;
    }
    size_t fsize = static_cast<size_t>(ifs.tellg());
    if (fsize < 8) {
        if (err) *err = "Pak smaller than 8 bytes";
        return false;
    }
    ifs.seekg(0);
    std::vector<uint8_t> comp(fsize);
    ifs.read(reinterpret_cast<char*>(comp.data()), static_cast<std::streamsize>(fsize));

    uncompressed_size_ = rd_u32(comp.data());
    flags_ = rd_u32(comp.data() + 4);

    std::vector<uint8_t> raw;
    raw.reserve(uncompressed_size_);

    size_t cpos = 8;
    std::vector<uint8_t> chunk;
    while (cpos < comp.size()) {
        if (cpos + 4 > comp.size()) {
            if (err) *err = "Truncated pak chunk header";
            return false;
        }
        uint32_t csz = rd_u32(comp.data() + cpos);
        cpos += 4;
        if (cpos + csz > comp.size()) {
            if (err) *err = "Truncated pak chunk payload";
            return false;
        }
        if (!zlib_inflate(comp.data() + cpos, csz, chunk, 65536, err)) return false;
        raw.insert(raw.end(), chunk.begin(), chunk.end());
        cpos += csz;
    }

    if (raw.size() != uncompressed_size_) {
        if (err) *err = "Pak uncompressed size mismatch";
        return false;
    }

    resources_.clear();
    std::unordered_set<std::string> scene_cache;
    size_t pos = 0;

    while (pos < raw.size()) {
        if (pos + 4 > raw.size()) return false;
        uint32_t nparams = rd_u32(raw.data() + pos);
        pos += 4;

        LoadedResource res;
        if(nparams>65536 || nparams>raw.size()-pos)return false;
        res.params.resize(nparams);
        for (uint32_t i = 0; i < nparams; ++i) {
            if (!ParamValue::readFromBuffer(raw.data(), raw.size(), pos, res.params[i])) {
                if (err) *err = "Failed reading ParamValue in pak";
                return false;
            }
        }
        if (res.params.empty() || res.params[0].tag != ParamValue::Tag::UInt32) return false;
        res.type = static_cast<ResourceType>(res.params[0].u32_val);
        if (res.params.size() > 1) res.name = res.params[1].str_val;

        if (res.type == ResourceType::ResGeo) {
            if (scene_cache.find(res.name) == scene_cache.end()) {
                scene_cache.insert(res.name);
                if (pos + 4 > raw.size()) return false;
                uint32_t sz = rd_u32(raw.data() + pos);
                pos += 4;
                if (pos + sz > raw.size()) return false;
                res.payload.assign(raw.data() + pos, raw.data() + pos + sz);
                pos += sz;
            }
        } else if (res.type == ResourceType::ResSound) {
            if (pos + 4 + 29 > raw.size()) return false;
            const uint32_t metadata=rd_u32(raw.data()+pos);
            pos += 4;
            if(metadata<29 || metadata>raw.size()-pos)return false;
            uint32_t used=29;
            const uint8_t* hdr = raw.data() + pos;
            res.bits_per_sample = rd_u32(hdr + 0);
            res.block_align     = rd_u32(hdr + 4);
            uint32_t nvar       = rd_u32(hdr + 8);
            res.sample_rate     = rd_u32(hdr + 12);
            res.volume          = rd_f32(hdr + 16);
            res.min_distance    = rd_f32(hdr + 20);
            res.interval        = rd_f32(hdr + 24);
            res.looping         = hdr[28]!=0;
            if(!nvar || nvar>256 || !std::isfinite(res.volume) || res.volume<0 ||
               !std::isfinite(res.min_distance) || res.min_distance<=0 ||
               !std::isfinite(res.interval) || res.interval<0 || res.interval>1 ||
               hdr[28]>1 || res.block_align==0 || res.sample_rate==0)return false;
            pos += 29;
            for (uint32_t v = 0; v < nvar; ++v) {
                if (pos + 4 > raw.size()) return false;
                uint32_t flen = rd_u32(raw.data() + pos);
                pos += 4;
                if (flen>raw.size()-pos || raw.size()-pos-flen<8 ||
                    flen>metadata-used || metadata-used-flen<8)return false;
                used+=flen+8;
                LoadedSoundVariant sv;
                sv.virtual_path.assign(reinterpret_cast<const char*>(raw.data() + pos), flen);
                pos += flen;
                sv.weight = rd_f32(raw.data() + pos);
                if(!std::isfinite(sv.weight) || sv.weight<0)return false;
                pos += 4;
                uint32_t pcm_sz = rd_u32(raw.data() + pos);
                pos += 4;
                if (pcm_sz>raw.size()-pos || pcm_sz%res.block_align)return false;
                sv.pcm.assign(raw.data() + pos, raw.data() + pos + pcm_sz);
                pos += pcm_sz;
                res.sound_variants.push_back(std::move(sv));
            }
            if(used!=metadata)return false;
        } else {
            if (pos + 4 > raw.size()) return false;
            uint32_t sz = rd_u32(raw.data() + pos);
            pos += 4;
            if (pos + sz > raw.size()) return false;
            res.payload.assign(raw.data() + pos, raw.data() + pos + sz);
            pos += sz;
        }
        resources_.push_back(std::move(res));
    }

    return true;
}

const LoadedResource* ResPack::findFile(const std::string& virtual_path) const {
    for (const auto& r : resources_) {
        if (r.type == ResourceType::ResFile && r.name == virtual_path) {
            return &r;
        }
    }
    return nullptr;
}

} // namespace artyshock
