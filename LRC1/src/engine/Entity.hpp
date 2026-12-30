#pragma once

#include "../core/Types.hpp"
#include "../core/ParamNode.hpp"
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>
#include <functional>
#include <memory>
#include <utility>
#include <unordered_set>

namespace artyshock {

/// Base entity class (TypeInfo @ 0x005aaa50, sizeof=0x0c).
class Entity : public RefCounted {
public:
    virtual const char* getClassName() const { return "Entity"; }
    virtual void onCreate() {}
    virtual void update(float /*dt*/) {}
    virtual void onEvent(const class Event& /*ev*/) {}

    std::string name;
};

/// Handle to Entity (TypeInfo @ 0x005aaa1c, sizeof=0x20).
struct HEntity final : RefCounted {
    uint32_t id = 0;
    Ptr<Entity> target;
    std::string context, state, template_name;
    bool enabled=true;
    bool active() const { return target && enabled; }
};

/// Base Event (TypeInfo @ 0x005aae58, sizeof=0x0c).
class Event : public Entity {
public:
    const char* getClassName() const override { return "Event"; }
    // Events are delivered synchronously. A sender can be absent, for
    // example when a streaming operation is initiated by the world.
    const Entity* sender=nullptr;
};

struct Abort final : Event {
    const char* getClassName() const override { return "Abort"; }
};
struct EventTime final : Event {
    const char* getClassName() const override { return "IAnim::EventTime"; }
    std::string clip;
    float time=0;
    bool crossed(float from,float to) const { return from<time && time<=to; }
};

struct EventCarWheel : Event { int wheel=-1; };
struct EventCarWheelBeginSlip final : EventCarWheel {
    const char* getClassName() const override { return "EventCarWheelBeginSlip"; }
};
struct EventCarWheelEndSlip final : EventCarWheel {
    const char* getClassName() const override { return "EventCarWheelEndSlip"; }
};
struct EventLocScene : Event {
    std::string scene;
    int detail=-1;
};
struct EventLocSceneAdd final : EventLocScene {
    const char* getClassName() const override { return "EventLocSceneAdd"; }
};
struct EventLocSceneRemove final : EventLocScene {
    const char* getClassName() const override { return "EventLocSceneRemove"; }
};
struct EventPhys : Event {
    // Frames carry the two presentation times. For solver events time
    // is the current simulation time and step is the fixed interval.
    float time=0, step=0, end_time=0;
};
struct EventPhysFrameBeg final : EventPhys {
    const char* getClassName() const override { return "EventPhysFrameBeg"; }
};
struct EventPhysFrameEnd final : EventPhys {
    const char* getClassName() const override { return "EventPhysFrameEnd"; }
};
struct EventPhysStepBeg final : EventPhys {
    const char* getClassName() const override { return "EventPhysStepBeg"; }
};
struct EventPhysStepEnd final : EventPhys {
    const char* getClassName() const override { return "EventPhysStepEnd"; }
};
struct EventPhysCollideBeg final : EventPhys {
    const char* getClassName() const override { return "EventPhysCollideBeg"; }
};
struct EventPhysCollideEnd final : EventPhys {
    const char* getClassName() const override { return "EventPhysCollideEnd"; }
};
struct EventPhysCollideContact final : EventPhys {
    const char* getClassName() const override { return "EventPhysCollideContact"; }
    Vec3 point{}, normal{};
    float penetration=0, relative_speed=0;
    // 0 is the chassis, 1..4 the four wheels, 5+ traffic, -1 scenery.
    int body=0, other=-1;
};

/// StateMachine (TypeInfo @ 0x005ab1cc, sizeof=0x3c).
class StateMachine : public Entity {
public:
    const char* getClassName() const override { return "StateMachine"; }
    std::string current_state = "start";
    std::string previous_state;
    bool transition(const std::string& next) {
        if(next.empty() || current_state==next)return false;
        previous_state=current_state;
        current_state=next;
        return true;
    }
    void onEvent(const Event& ev) override {
        if(dynamic_cast<const Abort*>(&ev) && !previous_state.empty()) {
            current_state=previous_state;
            previous_state.clear();
        }
    }
};

/// SimpleObj (TypeInfo @ 0x005aa984, sizeof=0x34).
class SimpleObj : public Entity {
public:
    const char* getClassName() const override { return "SimpleObj"; }
    Mat4 transform;
    bool visible=true;
    bool seen() const { return visible; }
    Vec3 pos() const { return {transform.m[12],transform.m[13],transform.m[14]}; }
};

/// Location (TypeInfo @ 0x005a9224, sizeof=0x78).
class Location : public Entity {
public:
    const char* getClassName() const override { return "Location"; }
    std::string location_path; // e.g. "Location:Frunze_nab\\loc_01"
};

/// Level (TypeInfo @ 0x005aa9b8, sizeof=0x5c).
class Level : public Entity {
public:
    const char* getClassName() const override { return "Level"; }
    std::string scene_name;
    struct Band { int detail; float preload,display; };
    std::vector<Band> bands;
    std::vector<std::string> detail_names;
    // The two thresholds select the foreground and prefetch contexts
    // independently. The lower level stays resident for a return trip.
    std::pair<int,int> detailAt(float distance) const {
        int visible=-1, backup=-2;
        for(const auto& band:bands) {
            if(distance>band.preload)break;
            if(distance>band.display) {
                backup=band.detail;
                break;
            }
            backup=visible;
            visible=band.detail;
        }
        return {visible,backup};
    }
    std::string level_name; // e.g. "level_frunze"
    std::vector<Ptr<Location>> locations;
    std::unordered_map<std::string,Mat4> locators;
    const Mat4* findLocator(const std::string& key) const {
        auto it=locators.find(key);
        return it==locators.end()?nullptr:&it->second;
    }
};

/// Game root controller (TypeInfo @ 0x005aa7ac, sizeof=0x0c, vtable @ 0x00568ab8).
class Game : public Entity {
public:
    const char* getClassName() const override { return "Game"; }
    bool running = false;
    std::string startup_context = "startup"; // 0x0046ebc7
};

struct EntityTemplateHeader {
    struct State { std::string name; uint32_t first=0,last=0; };
    std::string template_name;
    std::string class_name;
    std::vector<std::string> property_names;
    std::vector<uint32_t> property_flags;
    std::vector<std::pair<uint32_t,uint32_t>> records;
    std::vector<State> states;
    const State* findState(const std::string& state) const;
};

// The startup pack contains the templates, commands and the list of
// mutually exclusive contexts on each streaming lane. The separate
// *_entity.bin files index local offsets in the per-context data.
struct EntityCatalog {
    struct Command { std::string op; std::vector<ParamValue> args; };
    std::unordered_map<std::string,EntityTemplateHeader> templates;
    std::unordered_map<std::string,std::vector<Command>> commands;
    std::vector<std::string> lanes;
    std::unordered_map<std::string,std::string> contexts;
    bool read(const std::vector<uint8_t>& data);
    const EntityTemplateHeader* find(const std::string& name) const;
};

class BinScriptDB final : public Entity {
public:
    const char* getClassName() const override { return "BinScriptDB"; }
    bool load(const std::vector<uint8_t>& data,size_t begin,size_t end);
    const ParsedParamBranch* find(const std::string& key) const;
    size_t size() const { return entries_.size(); }
private:
    std::unordered_map<std::string,ParsedParamBranch> entries_;
};

/// Entity Manager (TypeInfo @ 0x005aa9ec, sizeof=0x7c, factory @ 0x00494800).
class EntityMng : public Entity {
public:
    const char* getClassName() const override { return "EntityMng"; }

    static EntityMng& instance();

    using Handle=Ptr<HEntity>;
    Handle registerEntity(const Ptr<Entity>& ent);
    Handle create(const std::string& type,const std::string& name);
    template<class T> Ptr<T> find(const std::string& key) const {
        return Ptr<T>(dynamic_cast<T*>(findEntity(key).get()));
    }
    Handle handle(uint32_t id) const;
    Handle named(const std::string& key) const {
        auto it=by_name_.find(key);
        return it==by_name_.end()?Handle{}:it->second;
    }
    Ptr<Entity> findEntity(const std::string& name) const;
    bool enable(uint32_t id,bool active=true);
    bool disable(uint32_t id) { return enable(id,false); }
    bool remove(uint32_t id);
    bool insertIntoCtx(uint32_t id,const std::string& ctx);
    bool removeFromCtx(uint32_t id) { return insertIntoCtx(id,{}); }
    bool activateCtx(const std::string& context);
    std::string getActiveCtx(const std::string& lane) const;
    Handle newEntity(const std::string& model,const std::string& name,const std::string& context);
    bool state(uint32_t id,const std::string& name);
    bool execCmds(const std::string& sequence);
    EntityCatalog catalog;
    void enqueue(std::function<void(EntityMng&)> command);
    void execCmds();
    void clear();
    size_t size() const { return index_.size(); }
    void broadcast(const Event& event);
    void updateAll(float dt);
    static std::vector<std::string> parseEntityBinSummary(const std::vector<uint8_t>& data);

private:
    uint32_t next_id_=1;
    std::unordered_map<std::string,std::string> active_contexts_;
    std::vector<Handle> entities_;
    // Reuse a snapshot across the contact callbacks of each 5 ms step.
    std::shared_ptr<const std::vector<Handle>> receivers_;
    std::unordered_map<uint32_t,Handle> index_;
    std::unordered_map<std::string,Handle> by_name_;
    std::vector<std::function<void(EntityMng&)>> commands_;
    bool active(const HEntity& h) const {
        if(!h.active() || h.context.empty())return h.active();
        auto lane=catalog.contexts.find(h.context);
        if(lane==catalog.contexts.end())return false;
        auto found=active_contexts_.find(lane->second);
        return found!=active_contexts_.end() && found->second==h.context;
    }
};

} // namespace artyshock
