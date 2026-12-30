#include "TypeRegistry.hpp"
#include "../engine/Engine.hpp"
#include <algorithm>
#include <utility>

namespace artyshock {
namespace {

template<class T>
Ptr<RefCounted> makeObject() {
    return Ptr<RefCounted>(new T());
}

} // namespace

TypeRegistry& TypeRegistry::instance() {
    static TypeRegistry reg;
    return reg;
}

void TypeRegistry::registerType(TypeInfo info) {
    types_[info.name] = std::move(info);
}

const TypeInfo* TypeRegistry::find(const std::string& name) const {
    auto it = types_.find(name);
    return it == types_.end() ? nullptr : &it->second;
}

std::size_t TypeRegistry::factoryCount() const {
    return std::count_if(types_.begin(), types_.end(),
                         [](const auto& entry) { return entry.second.create_fn != nullptr; });
}

void* TypeRegistry::createInstance(const std::string& name) const {
    auto object = create(name);
    if (object) object->addRef(); // one reference survives the local handle
    return object.get();
}

void TypeRegistry::destroyInstance(void* handle) noexcept {
    if (handle) static_cast<RefCounted*>(handle)->release();
}

void registerAllOriginalClasses() {
    // The local static in instance() initializes the table once, even if a
    // client queries it before starting the game.
    (void)TypeRegistry::instance();
}

const TypeInfo* TypeRegistry::find(const std::string& name,Demo demo) const {
    const auto* t=find(name);
    return t && t->sizeFor(demo)?t:nullptr;
}

size_t TypeRegistry::typeCount(Demo demo,bool concreteOnly) const {
    return std::count_if(types_.begin(),types_.end(),[&](const auto& pair) {
        const auto& t=pair.second;
        return t.sizeFor(demo) && (!concreteOnly || t.create_fn);
    });
}

bool TypeRegistry::isA(const std::string& derived,const std::string& base,Demo demo) const {
    auto t=find(derived,demo);
    for(size_t depth=0;t && depth<types_.size();++depth) {
        if(t->name==base)return true;
        if(t->base_name.empty())break;
        t=find(t->base_name,demo);
    }
    return false;
}

TypeRegistry::TypeRegistry() {
    // The two serialized class tables use different 32-bit layouts.
    // Zero denotes a class absent from that demo. Interfaces and base
    // events without a creating constructor remain non-instantiable.
    auto reg=[this](const char* name,const char* parent,uint32_t city,uint32_t garage,
                    TypeInfo::CreateFn ctor=nullptr) {
        registerType({name,parent,city,garage,ctor});
    };
    //    Name                         Parent                    Frunze  MEGA  SDK constructor
    reg("AICar",                     "Entity",                    56,    56, &makeObject<AICar>);
    reg("Car",                       "Entity",                   356,   372, &makeObject<Car>);
    reg("CarChassis",                "CarModelNode",            2408,  2408, &makeObject<CarChassis>);
    reg("CarWing",                   "CarModelNode",              12,    12, &makeObject<CarWing>);
    reg("CarDriveLine",              "CarModelNode",             568,   568, &makeObject<CarDriveLine>);
    reg("CarEngine",                 "CarModelNode",             300,   300, &makeObject<CarEngine>);
    reg("CarClutch",                 "CarModelNode",              28,    28, &makeObject<CarClutch>);
    reg("CarGearbox",                "CarModelNode",              88,    88, &makeObject<CarGearbox>);
    reg("CarDifferential",           "CarModelNode",              24,    24, &makeObject<CarDifferential>);
    reg("EventCarWheel",             "Event",                     16,    16);
    reg("EventCarWheelBeginSlip",    "EventCarWheel",             16,    16, &makeObject<EventCarWheelBeginSlip>);
    reg("EventCarWheelEndSlip",      "EventCarWheel",             16,    16, &makeObject<EventCarWheelEndSlip>);
    reg("CarModel",                  "CarModelNode",            2992,  2992, &makeObject<CarModel>);
    reg("CarModelNode",              "ParamNode",                 12,    12, &makeObject<CarModelNode>);
    reg("CarSuspension",             "CarModelNode",            1120,  1120, &makeObject<CarSuspension>);
    reg("CarSuspFront",              "CarSuspension",           1152,  1152, &makeObject<CarSuspFront>);
    reg("CarSuspRear",               "CarSuspension",           1124,  1124, &makeObject<CarSuspRear>);
    reg("CarWheel",                  "CarModelNode",             512,   512, &makeObject<CarWheel>);
    reg("CarRim",                    "CarModelNode",              24,    24, &makeObject<CarRim>);
    reg("CarTire",                   "CarModelNode",              76,    76, &makeObject<CarTire>);
    reg("CarCamera",                 "Entity",                   208,   208, &makeObject<CarCamera>);
    reg("CarHUD",                    "Entity",                    48,    48, &makeObject<CarHUD>);
    reg("Location",                  "Entity",                   120,   120, &makeObject<Location>);
    reg("EventLocScene",             "Event",                     16,    16);
    reg("EventLocSceneAdd",          "EventLocScene",             16,    16, &makeObject<EventLocSceneAdd>);
    reg("EventLocSceneRemove",       "EventLocScene",             16,    16, &makeObject<EventLocSceneRemove>);
    reg("Material",                  "Entity",                    44,    52, &makeObject<Material>);
    reg("MaterialDB",                "Entity",                    28,    28, &makeObject<MaterialDB>);
    reg("EventPhys",                 "Event",                     12,    12);
    reg("EventPhysFrameBeg",         "EventPhys",                 20,    20, &makeObject<EventPhysFrameBeg>);
    reg("EventPhysFrameEnd",         "EventPhys",                 20,    20, &makeObject<EventPhysFrameEnd>);
    reg("EventPhysCollideBeg",       "EventPhys",                 12,    12, &makeObject<EventPhysCollideBeg>);
    reg("EventPhysCollideContact",   "EventPhys",                 24,    24, &makeObject<EventPhysCollideContact>);
    reg("EventPhysCollideEnd",       "EventPhys",                 12,    12, &makeObject<EventPhysCollideEnd>);
    reg("EventPhysStepBeg",          "EventPhys",                 20,    20, &makeObject<EventPhysStepBeg>);
    reg("EventPhysStepEnd",          "EventPhys",                 20,    20, &makeObject<EventPhysStepEnd>);
    reg("PhysWorld",                 "Entity",                    88,    88, &makeObject<PhysWorld>);
    reg("AIAccidentControl",         "",                          20,    20, &makeObject<AIAccidentControl>);
    reg("AIAmbientCar",              "Entity",                   636,   636, &makeObject<AIAmbientCar>);
    reg("AIBubble",                  "Entity",                   360,   368, &makeObject<AIBubble>);
    reg("AIIntersection",            "AIRoad",                   116,   116, &makeObject<AIIntersection>);
    reg("AILane",                    "",                          76,    76, &makeObject<AILane>);
    reg("AIFlatLane",                "AILane",                    76,    76, &makeObject<AIFlatLane>);
    reg("AIBezierLane",              "AILane",                    80,    80, &makeObject<AIBezierLane>);
    reg("AIBSplineLane",             "AILane",                   100,   100, &makeObject<AIBSplineLane>);
    reg("AIOpponentCar",             "AIAmbientCar",             636,   636, &makeObject<AIOpponentCar>);
    reg("AIRoad",                    "",                          92,    92, &makeObject<AIRoad>);
    reg("AIRout",                    "",                          56,    72, &makeObject<AIRout>);
    reg("AITrafficControl",          "",                           8,     8, &makeObject<AITrafficControl>);
    reg("AITrafficLightSet",         "",                           8,     8, &makeObject<AITrafficLightSet>);
    reg("WheelTrace",                "Entity",                137148,137148, &makeObject<WheelTrace>);
    reg("Game",                      "Entity",                    12,    12, &makeObject<Game>);
    reg("ParamNode",                 "",                          12,    12);
    reg("GeomBox",                   "GeomConvex",               164,   164, &makeObject<GeomBox>);
    reg("GeomBSP",                   "GeomShape",                100,   100, &makeObject<GeomBSP>);
    reg("GeomConvex",                "GeomShape",                100,   100);
    reg("GeomScene",                 "",                         104,   104, &makeObject<GeomScene>);
    reg("GeomShape",                 "",                          96,    96);
    reg("GeomSphere",                "GeomConvex",               116,   116, &makeObject<GeomSphere>);
    reg("GeomTrimSphere",            "GeomConvex",               168,   168, &makeObject<GeomTrimSphere>);
    reg("SimpleObj",                 "Entity",                    52,    52, &makeObject<SimpleObj>);
    reg("Level",                     "Entity",                    92,    92, &makeObject<Level>);
    reg("Entity",                    "",                          12,    12);
    reg("HEntity",                   "",                          32,    32, &makeObject<HEntity>);
    reg("EntityMng",                 "",                         124,   124, &makeObject<EntityMng>);
    reg("ISceneMgr",                 "",                           8,     8);
    reg("SceneMgr",                  "ISceneMgr",                136,   340, &makeObject<SceneMgr>);
    reg("Event",                     "",                          12,    12);
    reg("Node::ICamera",             "Node::ITransform",          12,    12);
    reg("Camera",                    "Node::ICamera",            364,   316, &makeObject<CameraNode>);
    reg("Node::ILocator",            "Node::ITransform",          12,    12);
    reg("Locator",                   "Node::ILocator",           360,   312, &makeObject<LocatorNode>);
    reg("Node::ILightPoint",         "Node::ILight",              12,     0);
    reg("LightPoint",                "Node::ILightPoint",        380,     0, &makeObject<LightPointNode>);
    reg("Node::ILightSpot",          "Node::ILight",              12,     0);
    reg("LightSpot",                 "Node::ILightSpot",         384,     0, &makeObject<LightSpotNode>);
    reg("Node::ILightDir",           "Node::ILight",              12,     0);
    reg("LightDir",                  "Node::ILightDir",          376,     0, &makeObject<LightDirNode>);
    reg("Enter",                     "Event",                     12,    12);
    reg("Exit",                      "Event",                     12,    12);
    reg("Abort",                     "Event",                     12,    12, &makeObject<Abort>);
    reg("StateMachine",              "Entity",                    60,    60, &makeObject<StateMachine>);
    reg("Node::ITransform",          "Entity",                    12,    12);
    reg("Transform",                 "Node::ITransform",         336,   288, &makeObject<TransformNode>);
    reg("Node::IMesh",               "Node::ITransform",          12,    12);
    reg("Mesh",                      "Node::IMesh",              368,   324, &makeObject<MeshNode>);
    reg("Resource",                  "",                          12,    12);
    reg("ResFile",                   "Resource",                  32,    32, &makeObject<ResFile>);
    reg("ResParticle",               "Resource",                  16,    16, &makeObject<ResParticle>);
    reg("ResAnim",                   "Resource",                  16,    16);
    reg("Tech",                      "Resource",                  16,    16);
    reg("ResTech",                   "Resource",                  16,    16);
    reg("ResPack",                   "Resource",                  28,    28, &makeObject<ResPack>);
    reg("ResGeo",                    "Resource",                  20,    20, &makeObject<ResGeo>);
    reg("ResImage",                  "Resource",                  16,    16, &makeObject<ResImage>);
    reg("ResSound",                  "Resource",                  16,    16, &makeObject<ResSound>);
    reg("ResFont",                   "Resource",                  20,    20, &makeObject<ResFont>);
    reg("Node::ILight",              "Node::ITransform",          12,    12);
    reg("Light",                     "Node::ILight",             364,   348, &makeObject<LightNode>);
    reg("Node::IParticle",           "Node::ITransform",          12,    12);
    reg("Particle",                  "Node::IParticle",          376,   328, &makeObject<TireSmokeSystem>);
    reg("Node::ISound",              "Node::ITransform",          12,    12);
    reg("Sound",                     "Node::ISound",             356,   308, &makeObject<SoundNode>);
    reg("BinScriptDB",               "Entity",                     0,    28, &makeObject<BinScriptDB>);
    reg("IAnim::EventTime",          "Event",                      0,    60, &makeObject<EventTime>);
}
} // namespace artyshock
