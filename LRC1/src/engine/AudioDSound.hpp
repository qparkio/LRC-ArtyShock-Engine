#pragma once

#include "../core/PakLoader.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

struct IDirectSound8;
struct IDirectSoundBuffer;
struct IDirectSound3DBuffer;
struct IDirectSound3DListener;

namespace artyshock {
class Car;

class ResSound : public RefCounted {
public:
    ~ResSound() override;
    std::string name;
    uint32_t sample_rate=44100,bits_per_sample=16,block_align=2;
    float volume=1.f,min_distance=1.f,interval=1.f;
    bool looping=false;
    std::vector<LoadedSoundVariant> variants;

    // PCM data are shared. Each independent emitter needs its own
    // playback cursor, level and 3D position even for the same variant.
    struct Channel {
        IDirectSoundBuffer* buffer=nullptr;
        IDirectSound3DBuffer* spatial=nullptr;
    };
    std::vector<Channel> channels;
    size_t choose(uint32_t random) const;
    float duration(size_t index) const;
    IDirectSoundBuffer* buffer(size_t index,size_t emitter=0);
};

// Simulation state is kept separate from DirectSound, including in a muted
// simulation. The 2005 sound manager queues a random variant ahead of time.
struct VehicleMix {
    struct Voice {
        int queued=-1,playing=-1;
        float scheduled=0,base=0,duration=0;
        float gain=1;
        Vec3 position{};
        unsigned starts=0;
    };
    float time=0,refreshed=-1;
    int gear=1;
    uint32_t seed=1,collision_slot=0,frequency=0;
    float offset=0;
    Vec3 source{};
    Voice shift;
    std::array<Voice,3> impacts;
    std::array<Voice,4> tires;
    uint32_t random();
    static float tireGain(float slip);
    static uint32_t rate(uint32_t sampleRate,float rpm,bool change);
    static long attenuation(float gain);
};

class AudioDSound {
    friend class DriveArchive;
public:
    AudioDSound() = default;
    AudioDSound(const AudioDSound&) = delete;
    AudioDSound& operator=(const AudioDSound&) = delete;
    ~AudioDSound();

    bool initialize(void* hwnd);
    void shutdown();
    void reset();
    Ptr<ResSound> registerSoundBank(const LoadedResource& res);

    void setMasterVolume(float gain);
    void updateVehicle(const Car& car,float dt);
    void playOneShot(const std::string& bank_name,float volume=1.f);

    size_t bankCount() const { return banks_.size(); }
    size_t bufferCount() const;
    size_t spatialCount() const;
    bool deviceReady() const { return dsound_!=nullptr; }
    bool listenerReady() const { return listener_!=nullptr; }
    const std::string& engineBankName() const { return engine_bank_; }
    const VehicleMix& mix() const { return mix_; }

private:
    using Voice=VehicleMix::Voice;
    void stopAll();
    void listener(const Car& car);
    void position(ResSound& sound,size_t index,size_t emitter,Vec3 source,float volume);
    void emit(ResSound& sound,Voice& voice,size_t emitter,Vec3 source,float gain);
    void motor(int gear,float rpm,Vec3 position,bool change);
    void resume();
    IDirectSound8* dsound_=nullptr;
    IDirectSoundBuffer* primary_=nullptr;
    IDirectSound3DListener* listener_=nullptr;
    std::unordered_map<std::string,Ptr<ResSound>> banks_;
    std::string engine_bank_;
    IDirectSoundBuffer* engine_=nullptr;
    float master_gain_=1.f;
    VehicleMix mix_;
};

} // namespace artyshock
