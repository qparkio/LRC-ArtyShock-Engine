#include "AudioDSound.hpp"
#include "../car/Car.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <windows.h>
#include <mmsystem.h>
#include <dsound.h>

namespace artyshock {
namespace {
constexpr const char* gears[]={"GearR","GearN","Gear1","Gear2","Gear3","Gear4","Gear5","Gear6"};

bool fillBuffer(IDirectSoundBuffer* buffer,const std::vector<uint8_t>& pcm) {
    void *first=nullptr,*second=nullptr;
    DWORD a=0,b=0;
    if(FAILED(buffer->Lock(0,DWORD(pcm.size()),&first,&a,&second,&b,0)))return false;
    bool complete=size_t(a)+b==pcm.size();
    if(complete) {
        if(a)std::memcpy(first,pcm.data(),a);
        if(b)std::memcpy(second,pcm.data()+a,b);
    }
    return SUCCEEDED(buffer->Unlock(first,a,second,b)) && complete;
}

void stop(IDirectSoundBuffer*& b) {
    if(b)b->Stop();
    b=nullptr;
}

void start(IDirectSoundBuffer* b,DWORD offset,bool loop) {
    if(!b)return;
    b->SetCurrentPosition(offset);
    b->Play(0,0,loop?DSBPLAY_LOOPING:0);
}
} // namespace

uint32_t VehicleMix::random() {
    // The sound manager uses the older Windows C runtime generator.
    seed=214013u*seed+2531011u;
    return (seed>>16)&32767u;
}

float VehicleMix::tireGain(float slip) {
    if(!(slip>.3f))return 0;
    const float t=std::min(1.f,(slip-.3f)/(5.f-.3f));
    const float t2=t*t;
    const float smooth=3.f*t2-2.f*t*t2;
    return smooth>0.f?std::min(1.f,.5f+smooth):0.f;
}

uint32_t VehicleMix::rate(uint32_t sampleRate,float rpm,bool change) {
    const float pitch=std::max(change?1000.f:1200.f,rpm)/2500.f;
    const float freq=sampleRate*pitch;
    return uint32_t(std::clamp(freq,float(DSBFREQUENCY_MIN),float(DSBFREQUENCY_MAX)));
}

long VehicleMix::attenuation(float gain) {
    if(!(gain>.01f))return DSBVOLUME_MIN;
    if(gain>=1.f)return DSBVOLUME_MAX;
    return long(5000.*std::log10(double(gain)));
}

ResSound::~ResSound() {
    for(auto& c:channels) {
        if(c.spatial)c.spatial->Release();
        if(c.buffer) { c.buffer->Stop(); c.buffer->Release(); }
    }
}

float ResSound::duration(size_t index) const {
    if(index>=variants.size() || !sample_rate || !block_align)return 0;
    return float(variants[index].pcm.size())/float(sample_rate*block_align);
}

size_t ResSound::choose(uint32_t random) const {
    float total=0;
    for(const auto& v:variants)if(!v.pcm.empty() && v.weight>0)total+=v.weight;
    const float sample=float(random&32767u)*total*(1.f/32767.f);
    float sum=0;
    for(size_t i=0;i<variants.size();++i) {
        const auto& v=variants[i];
        if(v.pcm.empty() || !(v.weight>0))continue;
        sum+=v.weight;
        if(sample<=sum)return i;
    }
    return variants.size();
}

IDirectSoundBuffer* ResSound::buffer(size_t index,size_t emitter) {
    if(index>=variants.size() || emitter>=channels.size()/variants.size())return nullptr;
    auto* b=channels[emitter*variants.size()+index].buffer;
    DWORD status=0;
    if(!b || FAILED(b->GetStatus(&status)))return nullptr;
    if((status&DSBSTATUS_BUFFERLOST) &&
       (FAILED(b->Restore()) || !fillBuffer(b,variants[index].pcm)))return nullptr;
    return b;
}

AudioDSound::~AudioDSound() { shutdown(); }

bool AudioDSound::initialize(void* hwnd) {
    shutdown();
    if(!hwnd)return true;
    if(FAILED(DirectSoundCreate8(nullptr,&dsound_,nullptr)) || !dsound_)return false;
    if(FAILED(dsound_->SetCooperativeLevel(static_cast<HWND>(hwnd),DSSCL_NORMAL))) {
        shutdown();
        return false;
    }
    // Keep the Windows endpoint format. Use a standard mono secondary
    // buffer if the driver does not provide the 3D interfaces.
    DSBUFFERDESC desc{};
    desc.dwSize=sizeof(desc);
    desc.dwFlags=DSBCAPS_PRIMARYBUFFER|DSBCAPS_CTRL3D|DSBCAPS_CTRLVOLUME;
    if(SUCCEEDED(dsound_->CreateSoundBuffer(&desc,&primary_,nullptr)) && primary_) {
        primary_->QueryInterface(IID_IDirectSound3DListener,reinterpret_cast<void**>(&listener_));
        if(listener_)listener_->SetDopplerFactor(0.f,DS3D_IMMEDIATE);
    }
    return true;
}

void AudioDSound::stopAll() {
    for(auto& entry:banks_)
        for(auto& c:entry.second->channels)if(c.buffer)c.buffer->Stop();
    engine_=nullptr;
    engine_bank_.clear();
}

void AudioDSound::reset() {
    stopAll();
    mix_={};
}

void AudioDSound::shutdown() {
    reset();
    banks_.clear();
    if(listener_) { listener_->Release(); listener_=nullptr; }
    if(primary_) { primary_->Release(); primary_=nullptr; }
    if(dsound_) { dsound_->Release(); dsound_=nullptr; }
    master_gain_=1;
}

size_t AudioDSound::bufferCount() const {
    size_t count=0;
    for(const auto& entry:banks_)for(const auto& c:entry.second->channels)if(c.buffer)++count;
    return count;
}

size_t AudioDSound::spatialCount() const {
    size_t count=0;
    for(const auto& entry:banks_)for(const auto& c:entry.second->channels)if(c.spatial)++count;
    return count;
}

Ptr<ResSound> AudioDSound::registerSoundBank(const LoadedResource& res) {
    Ptr<ResSound> sound(new ResSound());
    sound->name=res.name;
    sound->sample_rate=res.sample_rate;
    sound->bits_per_sample=res.bits_per_sample;
    sound->block_align=res.block_align;
    sound->variants=res.sound_variants;
    sound->volume=res.volume;
    sound->min_distance=res.min_distance;
    sound->interval=res.interval;
    sound->looping=res.looping;
    const auto bits=sound->bits_per_sample,align=sound->block_align;
    if(dsound_ && (bits==8 || bits==16) && (align==bits/8 || align==bits/4) &&
       sound->sample_rate>=DSBFREQUENCY_MIN && sound->sample_rate<=DSBFREQUENCY_MAX) {
        WAVEFORMATEX fmt{};
        fmt.wFormatTag=WAVE_FORMAT_PCM;
        fmt.nChannels=WORD(align/(bits/8));
        fmt.nSamplesPerSec=sound->sample_rate;
        fmt.wBitsPerSample=WORD(bits);
        fmt.nBlockAlign=WORD(align);
        fmt.nAvgBytesPerSec=fmt.nSamplesPerSec*align;
        const size_t voices=res.name=="Skid"?4:res.name=="Collision"?3:1;
        const size_t variants=sound->variants.size();
        sound->channels.resize(voices*variants);
        for(size_t i=0;i<sound->channels.size();++i) {
            const auto& pcm=sound->variants[i%variants].pcm;
            if(pcm.size()<DSBSIZE_MIN || pcm.size()>DSBSIZE_MAX || pcm.size()%align)continue;
            DSBUFFERDESC desc{};
            desc.dwSize=sizeof(desc);
            desc.dwFlags=DSBCAPS_CTRLVOLUME|DSBCAPS_CTRLFREQUENCY;
            if(listener_ && fmt.nChannels==1)desc.dwFlags|=DSBCAPS_CTRL3D|DSBCAPS_CTRLPOSITIONNOTIFY;
            desc.dwBufferBytes=DWORD(pcm.size());
            desc.lpwfxFormat=&fmt;
            auto& channel=sound->channels[i];
            auto*& b=channel.buffer;
            auto* original=sound->channels[i%variants].buffer;
            if(!original || FAILED(dsound_->DuplicateSoundBuffer(original,&b))) {
                if(FAILED(dsound_->CreateSoundBuffer(&desc,&b,nullptr))) {
                    desc.dwFlags=DSBCAPS_CTRLVOLUME|DSBCAPS_CTRLFREQUENCY;
                    if(FAILED(dsound_->CreateSoundBuffer(&desc,&b,nullptr)))continue;
                }
                if(!fillBuffer(b,pcm)) { b->Release(); b=nullptr; continue; }
            }
            b->SetVolume(VehicleMix::attenuation(master_gain_*sound->volume));
            if(listener_ && SUCCEEDED(b->QueryInterface(IID_IDirectSound3DBuffer,
                reinterpret_cast<void**>(&channel.spatial))))
                channel.spatial->SetMinDistance(sound->min_distance,DS3D_IMMEDIATE);
        }
    }
    if(banks_.count(res.name))reset();
    banks_[res.name]=sound;
    return sound;
}

void AudioDSound::setMasterVolume(float gain) {
    gain=std::isfinite(gain)?std::clamp(gain,0.f,1.f):1.f;
    if(gain==master_gain_)return;
    master_gain_=gain;
    for(auto& entry:banks_) {
        auto& sound=*entry.second;
        for(auto& c:sound.channels)
            if(c.buffer)c.buffer->SetVolume(VehicleMix::attenuation(gain*sound.volume));
    }
}

void AudioDSound::listener(const Car& car) {
    if(!listener_)return;
    const auto& camera=car.camera;
    auto front=dynamics::unit(camera.forward);
    auto top=dynamics::unit(camera.up);
    const auto eye=camera.eye;
    listener_->SetPosition(eye.x,eye.y,eye.z,DS3D_DEFERRED);
    listener_->SetOrientation(front.x,front.y,front.z,top.x,top.y,top.z,DS3D_DEFERRED);
    listener_->CommitDeferredSettings();
}

void AudioDSound::position(ResSound& sound,size_t index,size_t emitter,Vec3 source,float volume) {
    if(auto* b=sound.buffer(index,emitter)) {
        auto& c=sound.channels[emitter*sound.variants.size()+index];
        if(c.spatial)c.spatial->SetPosition(source.x,source.y,source.z,DS3D_IMMEDIATE);
        b->SetVolume(VehicleMix::attenuation(master_gain_*sound.volume*volume));
    }
}

void AudioDSound::emit(ResSound& sound,Voice& voice,size_t emitter,Vec3 source,float gain) {
    if(sound.variants.empty())return;
    voice.position=source;
    voice.gain=gain;
    float carry=0;
    if(voice.queued>=0) {
        const size_t next=size_t(voice.queued);
        if(next>=sound.variants.size())return;
        if(auto* b=sound.buffer(next,emitter))b->Stop();
        voice.playing=voice.queued;
        ++voice.starts;
        position(sound,next,emitter,source,gain);
        start(sound.buffer(next,emitter),0,false);
        carry=(voice.duration-(voice.scheduled-voice.base+sound.duration(next)))*(1.f-sound.interval);
        voice.base+=voice.duration-carry;
    } else {
        // The first Play on a bank with alternatives only queues a variant.
        // Looping sounds consume it on the next scheduled service tick.
        voice.base=mix_.time;
    }
    const size_t chosen=sound.choose(mix_.random());
    if(chosen>=sound.variants.size())return;
    voice.queued=int(chosen);
    float weight=0;
    for(const auto& v:sound.variants)weight+=v.weight;
    const float seconds=sound.duration(chosen);
    voice.duration=seconds/weight+carry;
    const float jitter=float(mix_.random())*(voice.duration-seconds)*(1.f/32767.f);
    voice.scheduled=voice.base+jitter;
}

void AudioDSound::motor(int gear,float rpm,Vec3 source,bool change) {
    if(gear<0 || gear>=int(std::size(gears)))return;
    auto it=banks_.find(gears[gear]);
    if(it==banks_.end() || it->second->variants.empty())return;
    auto& sound=*it->second;
    if(engine_bank_!=it->first || change) {
        stop(engine_);
        engine_bank_=it->first;
        mix_.gear=gear;
        mix_.offset=float(mix_.random()%1024)/1024.f;
    }
    mix_.frequency=VehicleMix::rate(sound.sample_rate,rpm,change);
    mix_.source=source;
    engine_=sound.buffer(0);
    if(!engine_)return;
    position(sound,0,0,source,1.f);
    engine_->SetFrequency(mix_.frequency);
    DWORD status=0;
    if(SUCCEEDED(engine_->GetStatus(&status)) && !(status&DSBSTATUS_PLAYING)) {
        const DWORD startByte=DWORD(mix_.offset*float(sound.variants[0].pcm.size()));
        start(engine_,startByte-startByte%sound.block_align,sound.looping);
    }
}

void AudioDSound::updateVehicle(const Car& car,float dt) {
    listener(car);
    mix_.time+=Car::vehicleInterval(dt);
    if(engine_bank_.empty())motor(mix_.gear,car.hud.rpm,car.position,false);
    auto skid=banks_.find("Skid");
    if(skid!=banks_.end() && skid->second->looping) {
        for(size_t i=0;i<4;++i) {
            auto& v=mix_.tires[i];
            if(v.queued>=0 && mix_.time>=v.scheduled)emit(*skid->second,v,i,v.position,v.gain);
        }
    }
    for(const auto& event:car.sound_cues) {
        if(event.kind==Car::SoundCue::Gear)motor(event.gear,event.rpm,event.position,true);
        else if(event.kind==Car::SoundCue::Shift) {
            auto at=banks_.find("GearShift");
            if(at!=banks_.end())emit(*at->second,mix_.shift,0,event.position,1.f);
        } else {
            auto at=banks_.find("Collision");
            if(at==banks_.end())continue;
            const size_t i=mix_.collision_slot;
            emit(*at->second,mix_.impacts[i],i,event.position,1.f);
            mix_.collision_slot=uint32_t((i+1)%mix_.impacts.size());
        }
    }
    if(skid!=banks_.end()) {
        auto& sound=*skid->second;
        for(size_t i=0;i<4;++i) {
            auto& v=mix_.tires[i];
            const auto& wheel=car.wheel(int(i));
            const float gain=wheel.grounded?VehicleMix::tireGain(wheel.slip_speed):0.f;
            if(gain>0) {
                const auto p=car.wheelBody(i).position;
                if(v.queued<0)emit(sound,v,i,p,gain);
                else { v.gain=gain; v.position=p; }
                if(v.playing>=0)position(sound,size_t(v.playing),i,p,gain);
            } else if(v.queued>=0) {
                for(size_t j=0;j<sound.variants.size();++j)
                    if(auto* b=sound.buffer(j,i))b->Stop();
                v.queued=v.playing=-1;
            }
        }
    }
    // Position and pitch are published only after the 50 ms interval.
    if(double(mix_.time-mix_.refreshed)>.05) {
        mix_.refreshed=mix_.time;
        motor(mix_.gear,car.hud.rpm,car.position,false);
    }
}

void AudioDSound::resume() {
    stopAll();
    if(!mix_.frequency)return;
    engine_bank_=gears[mix_.gear];
    auto it=banks_.find(engine_bank_);
    if(it!=banks_.end()) {
        auto& sound=*it->second;
        if((engine_=sound.buffer(0))) {
            position(sound,0,0,mix_.source,1.f);
            if(mix_.frequency)engine_->SetFrequency(mix_.frequency);
            const auto byte=DWORD(mix_.offset*float(sound.variants[0].pcm.size()));
            start(engine_,byte-byte%sound.block_align,sound.looping);
        }
    }
    auto skid=banks_.find("Skid");
    if(skid!=banks_.end())for(size_t i=0;i<mix_.tires.size();++i) {
        const auto& v=mix_.tires[i];
        if(v.playing>=0) {
            position(*skid->second,size_t(v.playing),i,v.position,v.gain);
            start(skid->second->buffer(size_t(v.playing),i),0,false);
        }
    }
}

void AudioDSound::playOneShot(const std::string& bank_name,float volume) {
    auto at=banks_.find(bank_name);
    if(at==banks_.end())return;
    auto& sound=*at->second;
    const size_t i=sound.choose(mix_.random());
    if(auto* b=sound.buffer(i)) {
        b->SetVolume(VehicleMix::attenuation(master_gain_*sound.volume*std::clamp(volume,0.f,1.f)));
        start(b,0,false);
    }
}
} // namespace artyshock
