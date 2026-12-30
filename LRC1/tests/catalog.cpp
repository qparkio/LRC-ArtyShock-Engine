// Public SDK surface and data-driven startup for both stock distributions.
#include "core/TypeRegistry.hpp"
#include "engine/Engine.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace artyshock;

namespace {
void require(bool ok,const std::string& msg) {
    if(!ok)throw std::runtime_error(msg);
}

void types(Demo demo) {
    const auto& t=TypeRegistry::instance();
    const bool garage=demo==Demo::MEGA;
    require(t.all().size()==105 && t.factoryCount()==80,"combined type table");
    require(t.typeCount(demo)==(garage?99:103) &&
            t.typeCount(demo,true)==(garage?77:78),"demo class counts");
    require(t.isA("GeomTrimSphere","GeomShape",demo) &&
            t.isA("CarTire","ParamNode",demo) &&
            t.isA("EventPhysCollideContact","Event",demo) &&
            !t.isA("CarTire","GeomSphere",demo),"parent chain");
    require(bool(t.createFor<LightPointNode>("LightPoint",demo))!=garage &&
            bool(t.createFor<BinScriptDB>("BinScriptDB",demo))==garage &&
            bool(t.createFor<EventTime>("IAnim::EventTime",demo))==garage,"demo-specific types");
    require(!t.create<Entity>("HEntity") && !t.create<>("ResTech") &&
            !t.create<>("Entity") && !t.create<>("Missing"),"invalid type or cast");
    for(const auto& [name,info]:t.all()) {
        auto object=t.createFor<>(name,demo);
        require(bool(object)==bool(info.sizeFor(demo) && info.create_fn),"factory "+name);
        if(!info.sizeFor(demo))continue;
        if(!info.base_name.empty())require(t.find(info.base_name,demo)!=nullptr,"base "+name);
        if(!object)continue;
        auto second=t.createFor<>(name,demo);
        require(object.get()!=second.get() && object->getRefCount()==1,"private instance "+name);
        if(auto* e=dynamic_cast<Entity*>(object.get()))
            require(name==e->getClassName(),"native class "+name);
    }
}

struct Listener final : Entity {
    int calls=0;
    std::function<void()> callback;
    void onEvent(const Event&) override { ++calls; if(callback)callback(); }
};

void lifecycle() {
    EntityMng m;
    Ptr<Listener> a(new Listener),b(new Listener),c(new Listener);
    a->name="a";
    auto first=m.registerEntity(a);
    auto second=m.registerEntity(b);
    a->callback=[&]{
        require(m.remove(first->id) && m.remove(second->id),"removal during event");
        m.registerEntity(c);
    };
    m.broadcast(Abort{});
    require(a->calls==1 && !b->calls && !c->calls && !first->target &&
            !m.named("a") && !m.handle(second->id),"snapshot lifetime");
    m.broadcast(Abort{});
    require(c->calls==1,"registration takes effect at the next event");
    int n=0;
    m.enqueue([&](auto& em){ ++n; em.enqueue([&](auto&){++n;}); });
    m.updateAll(0);
    require(n==1,"reentrant enqueue");
    m.updateAll(0);
    require(n==2,"deferred callback");
    m.clear();
    require(!m.size(),"clear");
    StateMachine machine;
    require(machine.transition("test") && !machine.transition("test"),"state transition");
    machine.onEvent(Abort{});
    require(machine.current_state=="start","abort state");
}

void catalog(const std::filesystem::path& data,bool garage) {
    ResPack boot;
    require(boot.loadFromFile(data/"pc/startup.pak"),"startup");
    EntityMng m;
    auto& cat=m.catalog;
    for(const auto& r:boot.resources()) {
        if(r.name!="tmp\\bin\\entity.bin")continue;
        require(cat.read(r.payload),"declarations");
        auto damaged=r.payload;
        damaged.pop_back();
        require(!cat.read(damaged),"truncated context list");
        damaged=r.payload;
        damaged.push_back(1);
        require(!cat.read(damaged),"unexpected trailing bytes");
    }
    require(cat.templates.size()==(garage?79:86) && cat.lanes.size()==(garage?3:17) &&
            cat.contexts.size()==(garage?4:62) && cat.commands.at("startup").size()==(garage?10:11),
            "template/command counts");
    for(const auto& [key,def]:cat.templates)
        require(TypeRegistry::instance().find(def.class_name,garage?Demo::MEGA:Demo::Frunze)!=nullptr,
                "unknown template class "+key);
    require(!m.execCmds("missing") && m.execCmds("startup") && m.size()==(garage?8:9),"startup commands");
    require(m.getActiveCtx("laneGlob")=="ctxGlob" && m.getActiveCtx("laneLevel1")=="ctxLevel1",
            "startup contexts");
    auto car=m.find<Car>("glob\\Car2112");
    require(car && &car->camera==m.find<CarCamera>("glob\\Camera").get() &&
            &car->hud==m.find<CarHUD>("glob\\CarHUD").get(),"HUD/camera ownership");
    require(!m.newEntity("unknown","unused","ctxGlob") && !m.activateCtx("missing"),"bad context");
    Ptr<Listener> l(new Listener);
    auto h=m.registerEntity(l);
    require(m.insertIntoCtx(h->id,"ctxGlob") && !m.insertIntoCtx(h->id,"missing"),"context guard");
    m.broadcast(Abort{});
    require(m.disable(h->id),"disable");
    m.broadcast(Abort{});
    require(m.enable(h->id) && m.removeFromCtx(h->id),"reactivate");
    m.broadcast(Abort{});
    require(l->calls==2,"delivery gate");
    auto it=cat.contexts.begin();
    for(auto jt=cat.contexts.begin();jt!=cat.contexts.end();++jt) {
        if(jt==it || jt->second!=it->second)continue;
        require(m.insertIntoCtx(h->id,it->first) && m.activateCtx(it->first),"select lane");
        m.broadcast(Abort{});
        require(m.activateCtx(jt->first) && m.getActiveCtx(it->second)==jt->first,"switch lane");
        m.broadcast(Abort{});
        require(l->calls==3,"exclusive contexts");
        break;
    }
    size_t pos=0;
    ParsedParamBranch branch;
    const uint8_t bytes[]={1,'a',1,0,0,0,3,0,0,0,0};
    require(!parseParamBranchBody(bytes,sizeof(bytes)-1,pos,"test",1,branch,0),"truncated float");
    pos=0;
    require(!parseParamBranchBody(bytes,sizeof(bytes),pos,"test",513,branch,0) &&
            !parseParamBranchBody(bytes,sizeof(bytes),pos,"test",1,branch,17),"branch bounds");
}

struct Observer final : Entity {
    int frames=0,steps=0,contacts=0,changes=0,adds=0,removes=0;
    float clock=0,solver=0,until=0;
    bool slip[4]{};
    enum class Phase { Idle, Frame, Contacts, Ready, Solving } phase=Phase::Idle;
    void onEvent(const Event& event) override {
        if(auto wheel=dynamic_cast<const EventCarWheel*>(&event)) {
            const int i=wheel->wheel;
            const bool next=dynamic_cast<const EventCarWheelBeginSlip*>(&event)!=nullptr;
            require(i>=0 && i<4 && slip[i]!=next && dynamic_cast<const Car*>(event.sender),
                    "unpaired slip change");
            slip[i]=next;
            ++changes;
        }
        if(auto loc=dynamic_cast<const EventLocScene*>(&event)) {
            require(!loc->scene.empty() && loc->detail>=0 && loc->detail<=2 &&
                    dynamic_cast<const Location*>(event.sender),"LOD event");
            if(dynamic_cast<const EventLocSceneAdd*>(loc))++adds;
            else ++removes;
        }
        auto p=dynamic_cast<const EventPhys*>(&event);
        if(!p)return;
        require(dynamic_cast<const PhysWorld*>(p->sender),"event sender");
        if(dynamic_cast<const EventPhysFrameBeg*>(p)) {
            require(phase==Phase::Idle && p->time==clock && p->end_time>=clock,"frame begin");
            until=p->end_time;
            phase=Phase::Frame;
        } else if(dynamic_cast<const EventPhysFrameEnd*>(p)) {
            require(phase==Phase::Frame && p->time==clock && p->end_time==until,"frame end");
            clock=until;
            phase=Phase::Idle;
            ++frames;
        } else if(dynamic_cast<const EventPhysCollideBeg*>(p)) {
            require(phase==Phase::Frame && p->time==solver && p->end_time<=until,"collision begin");
            phase=Phase::Contacts;
        } else if(auto c=dynamic_cast<const EventPhysCollideContact*>(p)) {
            require(phase==Phase::Contacts && c->body>=0 && c->other>=-1 &&
                    std::isfinite(c->relative_speed) && c->penetration>=0,"contact");
            ++contacts;
        } else if(dynamic_cast<const EventPhysCollideEnd*>(p)) {
            require(phase==Phase::Contacts,"collision end");
            phase=Phase::Ready;
        } else if(dynamic_cast<const EventPhysStepBeg*>(p)) {
            require(phase==Phase::Ready && p->time==solver && p->step==.005f,"step begin");
            phase=Phase::Solving;
        } else if(dynamic_cast<const EventPhysStepEnd*>(p)) {
            solver+=.005f;
            require(phase==Phase::Solving && p->time==solver && p->step==.005f,"step end");
            phase=Phase::Frame;
            ++steps;
        }
    }
};

void loaded(const std::filesystem::path& data,bool garage) {
    CEngine engine;
    require(engine.initialize(nullptr,data,true,true) && engine.ready(),"world");
    auto& m=engine.entities();
    auto car=m.find<Car>("glob\\Car2112");
    auto level=m.find<Level>("glob\\Level");
    auto db=m.find<MaterialDB>("glob\\MaterialDB");
    auto tr=m.find<WheelTrace>("glob\\wheelTrace");
    auto params=m.find<BinScriptDB>("glob\\CarPhysDB");
    require(car && car.get()==&engine.playerCar() && car->events==&m,"active player");
    require(bool(params)==garage,"parameter library selection");
    if(params) {
        require(params->size()==5 && !params->find("missing"),"parameter library size");
        for(auto key:{"Vaz2112_Chassis","Vaz211x_DriveLine","Vaz211x_Wheel",
                       "Vaz211x_SuspFront","Vaz211x_SuspRear"})
            require(params->find(key)!=nullptr,key);
        require(!params->load({0,0},0,3) && params->size()==5,"parameter bounds");
    }
    require(level && level->level_name==(garage?"level_mega":"level_frunze") &&
            level->locations.size()==(garage?1:15),"level");
    require(level->detail_names==(garage?std::vector<std::string>{"H"}:
            std::vector<std::string>{"L","M"}),"detail levels");
    if(!garage) {
        require(level->detailAt(650)==std::make_pair(-1,-2) &&
                level->detailAt(610)==std::make_pair(-1,2) &&
                level->detailAt(300)==std::make_pair(2,-1) &&
                level->detailAt(90)==std::make_pair(2,1) &&
                level->detailAt(50)==std::make_pair(1,2),"visible/prefetch pairs");
    }
    require(db && db->materials.size()==3 &&
            db->materials.at("asphalt").get()==engine.physics().roadMaterial() &&
            db->materials.at("grass")->slip_threshold==.3f,"contact materials");
    require(tr && tr->material=="wrtace" && tr->tile_width==.25f && tr->u_alt==.5f &&
            tr->limit==10000 && tr->fade==2000,"archive wheel trace parameters");
    require(car->hud.images[0]=="im\\tacho" && car->hud.images[4]=="im\\shift1","gauge images");
    Ptr<Observer> log(new Observer);
    auto h=m.registerEntity(log);
    CarControlState keys;
    for(int i=0;i<320;++i) {
        keys.throttle=i>=180?1.f:0.f;
        engine.input().setTestInput(keys);
        engine.tick(i==0?1.f:1.f/60.f,false);
    }
    require(log->frames==320 && log->steps>1000 && log->contacts>1000 &&
            log->phase==Observer::Phase::Idle && log->changes>0,"driving callbacks");
    require(garage?(!log->adds && !log->removes):(log->adds==4 && log->removes==3),"scene callbacks");
    for(int i=0;i<4;i++)require(car->wheel(i).in_slip==log->slip[i],"last slip state");
    std::cout<<log->frames<<" frames, "<<log->steps<<" steps, "<<log->contacts<<" contacts, "
             <<log->changes<<" slip changes, "<<log->adds<<" loads, "<<log->removes<<" unloads\n";
    engine.shutdown();
    require(!car->events && !h->target && !m.size() && !engine.ready(),"shutdown");
    require(engine.initialize(nullptr,data,true,true) && engine.ready() &&
            &engine.playerCar()!=car.get() && !car->events,"reinitialization");
}
}

int main(int argc,char** argv) try {
    if(argc!=2)return 2;
    const std::filesystem::path data=argv[1];
    const bool garage=std::filesystem::exists(data/"pc/sm2/mega_loc_01_H.pak");
    types(garage?Demo::MEGA:Demo::Frunze);
    lifecycle();
    catalog(data,garage);
    loaded(data,garage);
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<"\n";
    return 1;
}
