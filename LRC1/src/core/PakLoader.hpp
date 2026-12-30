#pragma once

#include "Types.hpp"
#include "ParamNode.hpp"
#include <cstdint>
#include <filesystem>
#include <string>
#include <unordered_set>
#include <vector>

namespace artyshock {

enum class ResourceType : uint32_t {
    ResFile   = 1, // Virtual binary file (entity.bin, states.bin, .rff)
    ResGeo    = 2, // 3D mesh/scene ("21.2")
    ResImage  = 3, // 2D texture ("2.11")
    ResFont   = 4, // Font / cubemap resource
    ResSound  = 5, // Sound bank + PCM variants
    ResAnim   = 6, // Animation (.aan)
    ResTech   = 8, // Shader / material technique
    ResPart   = 9, // Particle resource
};

struct LoadedSoundVariant {
    std::string virtual_path;
    float weight = 1.0f;
    std::vector<uint8_t> pcm;
};

struct LoadedResource {
    ResourceType type = ResourceType::ResFile;
    std::string name;
    std::vector<ParamValue> params;
    std::vector<uint8_t> payload;
    // Type 5 SoundBank fields:
    uint32_t bits_per_sample = 16;
    uint32_t block_align = 2;
    uint32_t sample_rate = 44100;
    float volume=1.f, min_distance=1.f, interval=1.f;
    bool looping=false;
    std::vector<LoadedSoundVariant> sound_variants;
};

struct ResFile final : RefCounted {
    std::string name;
    std::vector<uint8_t> bytes;
    bool load(const LoadedResource& r) {
        if(r.type!=ResourceType::ResFile)return false;
        name=r.name;
        bytes=r.payload;
        return true;
    }
};
struct ResParticle final : RefCounted {
    std::string name;
    std::vector<ParamValue> parameters;
    std::vector<uint8_t> data;
    bool load(const LoadedResource& r) {
        if(r.type!=ResourceType::ResPart)return false;
        name=r.name;
        parameters=r.params;
        data=r.payload;
        return true;
    }
};

/// Reconstructed ResPack / PakStream loader (0x004bb620, 0x004bac80, 0x004bd810).
class ResPack : public RefCounted {
public:
    bool loadFromFile(const std::filesystem::path& pak_path, std::string* err = nullptr);

    const std::vector<LoadedResource>& resources() const { return resources_; }
    uint32_t uncompressedSize() const { return uncompressed_size_; }
    uint32_t flags() const { return flags_; }

    /// Finds the first ResFile matching `virtual_path` (e.g. "tmp\\bin\\entity.bin").
    const LoadedResource* findFile(const std::string& virtual_path) const;

private:
    uint32_t uncompressed_size_ = 0;
    uint32_t flags_ = 0;
    std::vector<LoadedResource> resources_;
};

} // namespace artyshock
