#include "Entity.hpp"
#include "SceneGraph.hpp"
#include "../car/Car.hpp"
#include "../core/TypeRegistry.hpp"
#include <algorithm>

namespace artyshock {

EntityMng& EntityMng::instance() {
    static EntityMng mgr;
    return mgr;
}

EntityMng::Handle EntityMng::registerEntity(const Ptr<Entity>& ent) {
    if(!ent)return {};
    if(!ent->name.empty()) {
        auto it=by_name_.find(ent->name);
        if(it!=by_name_.end())return it->second->target.get()==ent.get()?it->second:Handle{};
    }
    Handle slot(new HEntity);
    while(!next_id_ || index_.count(next_id_))++next_id_;
    slot->id=next_id_++;
    slot->target=ent;
    receivers_.reset();
    entities_.push_back(slot);
    index_.emplace(slot->id,slot);
    if(!ent->name.empty())by_name_.emplace(ent->name,slot);
    ent->onCreate();
    return slot;
}

EntityMng::Handle EntityMng::create(const std::string& type,const std::string& name) {
    Ptr<Entity> ent;
    // The global camera and dashboard are created by the level script
    // before its player. Bind the same instances that receive updates.
    if(type=="Car" && name=="glob\\Car2112") {
        ent=new Car(find<CarCamera>("glob\\Camera"),find<CarHUD>("glob\\CarHUD"));
    } else ent=TypeRegistry::instance().create<Entity>(type);
    if(!ent)return {};
    ent->name=name;
    return registerEntity(ent);
}

EntityMng::Handle EntityMng::handle(uint32_t id) const {
    auto it=index_.find(id);
    return it==index_.end()?Handle{}:it->second;
}

Ptr<Entity> EntityMng::findEntity(const std::string& name) const {
    auto it=by_name_.find(name);
    return it==by_name_.end()?Ptr<Entity>{}:it->second->target;
}

bool EntityMng::enable(uint32_t id,bool active) {
    auto h=handle(id);
    if(!h)return false;
    h->enabled=active;
    return true;
}

bool EntityMng::insertIntoCtx(uint32_t id,const std::string& context) {
    auto h=handle(id);
    if(!h)return false;
    if(!context.empty() && !catalog.contexts.count(context))return false;
    h->context=context;
    return true;
}

bool EntityMng::remove(uint32_t id) {
    auto h=handle(id);
    if(!h)return false;
    index_.erase(id);
    for(auto it=by_name_.begin();it!=by_name_.end();) {
        if(it->second.get()==h.get())it=by_name_.erase(it);
        else ++it;
    }
    receivers_.reset();
    h->target=nullptr;
    return true;
}

void EntityMng::clear() {
    for(auto& h:entities_)h->target=nullptr;
    receivers_.reset();
    entities_.clear();
    index_.clear();
    by_name_.clear();
    commands_.clear();
    active_contexts_.clear();
    catalog={};
}

void EntityMng::enqueue(std::function<void(EntityMng&)> command) {
    if(command)commands_.push_back(std::move(command));
}

void EntityMng::execCmds() {
    // Defer commands submitted during callbacks until the next boundary.
    decltype(commands_) pending;
    pending.swap(commands_);
    for(auto& command:pending)command(*this);
    entities_.erase(std::remove_if(entities_.begin(),entities_.end(),
        [](const Handle& h){return !h->target;}),entities_.end());
}

void EntityMng::broadcast(const Event& ev) {
    // Keep the receiver alive even if its handler removes itself. Do not
    // deliver an event to receivers created during the same broadcast.
    if(!receivers_)receivers_=std::make_shared<const std::vector<Handle>>(entities_);
    const auto list=receivers_;
    for(const auto& h:*list) {
        if(!active(*h))continue;
        auto target=h->target;
        target->onEvent(ev);
    }
}

void EntityMng::updateAll(float dt) {
    execCmds();
    const auto list=entities_;
    for(const auto& h:list) {
        if(!active(*h))continue;
        auto target=h->target;
        target->update(dt);
    }
}

std::vector<std::string> EntityMng::parseEntityBinSummary(const std::vector<uint8_t>& data) {
    EntityCatalog defs;
    if(!defs.read(data))return {};
    std::vector<std::string> names;
    names.reserve(defs.templates.size());
    for(const auto& item:defs.templates)names.push_back(item.first);
    std::sort(names.begin(),names.end());
    return names;
}

} // namespace artyshock
