#include "Engine.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <string_view>

namespace artyshock {
namespace {
using namespace dynamics;
struct InvalidStock {};
void require(bool ok) { if(!ok)throw InvalidStock{}; }

// The saved entity table uses payload sizes at the *end* of a record.
// Work backwards to keep every read inside the corresponding record.
// Names and transforms are the only data we consume. No saved class is
// instantiated and no archived script or resource path is executed.
struct Slice {
    const uint8_t* p;
    size_t left;
    Slice take(size_t n) {
        require(n<=left);
        Slice out{p,n};
        p+=n;
        left-=n;
        return out;
    }
    template<class T> T read() {
        T x;
        std::memcpy(&x,take(sizeof x).p,sizeof x);
        return x;
    }
    uint32_t word() { return read<uint32_t>(); }
    float real() {
        const float f=read<float>();
        require(std::isfinite(f) && std::abs(f)<100000.f);
        return f;
    }
    std::string_view name() {
        auto s=take(read<uint8_t>());
        return {reinterpret_cast<const char*>(s.p),s.left};
    }
};

struct Record { std::string_view name; Slice data{}; };

struct Table {
    size_t car=SIZE_MAX, camera=SIZE_MAX, level=SIZE_MAX;
    std::vector<Record> rows;

    Table(Slice file,const EntityCatalog& catalog,bool mega) {
        const uint32_t n=file.word();
        const uint32_t bindings=file.word();
        require(n>0 && n<=16384 && n<=file.left/13 && bindings<=n);
        for(unsigned j=0;j<bindings;++j) {
            const auto key=file.name();
            const auto id=file.word();
            require(id<n);
            if(key=="glob\\Car2112")car=id;
            else if(key=="glob\\Camera")camera=id;
            else if(key=="glob\\Level")level=id;
        }
        require(car<n && camera<n && level<n);
        for(size_t i=0;i<catalog.contexts.size();++i) {
            require(file.word()<=4);
            auto count=file.word();
            require(count<=n);
            for(unsigned j=0;j<count;++j)require(file.word()<n);
        }
        rows.resize(n);
        for(size_t i=n;i>0;--i) {
            require(file.left>=4);
            file.left-=4;
            const size_t size=Slice{file.p+file.left,4}.word();
            require(size<=file.left);
            file.left-=size;
            Record& row=rows[i-1];
            row.data={file.p+file.left,size};
            // Each header has flags, a context field, a byte-prefixed
            // template name, then zero to three state indices.
            const size_t end=file.left;
            bool matched=false;
            for(size_t back=10;back<=end && back<=8+256+12;++back) {
                Slice header{file.p+end-back,back};
                const unsigned tag=header.word()>>24;
                if(tag!=0x2c && tag!=0x3c && tag!=0xb8 && tag!=0xf8)continue;
                if(header.word()!=0 || !header.p[0] || header.p[0]>=header.left)continue;
                const auto type=header.name();
                if(tag==0x2c ? header.left!=0 : (header.left<4 || header.left>12 || header.left%4))continue;
                if(std::any_of(type.begin(),type.end(),[](unsigned char c){return c<32 || c>126;}))continue;
                row.name=type;
                file.left-=back;
                matched=true;
                break;
            }
            require(matched);
        }
        require(file.left==0);
        require(rows[camera].name=="camera" && rows[car].name=="Car2112");
        require(rows[level].name==(mega?"level_mega":"level_frunze"));
    }
};

struct Node {
    Mat4 transform;
    std::string_view name;
    std::vector<size_t> children;
    Node(const Table& table,size_t id) {
        require(id<table.rows.size());
        auto r=table.rows[id].data;
        const auto n=r.word();
        require(n<128 && n<=r.left/4);
        for(uint32_t i=0;i<n;++i) {
            const auto child=r.word();
            require(child<table.rows.size() && child>id);
            children.push_back(child);
        }
        for(unsigned i=0;i<16;++i)
            if(i%4!=3)transform.m[i]=r.real();
        require(r.word()==17 && r.read<uint8_t>()==0);
        name=r.name();
    }
    Node child(const Table& table,std::string_view key) const {
        for(auto id:children) {
            if(table.rows[id].name!="Transform")continue;
            Node node(table,id);
            if(node.name==key)return node;
        }
        throw InvalidStock{};
    }
};

Vec3 row(const Mat4& mat,int offset) {
    return {mat.m[offset],mat.m[offset+1],mat.m[offset+2]};
}

Quat rotation(const Mat4& mat) {
    const auto r=row(mat,0),u=row(mat,4),f=row(mat,8);
    for(Vec3 axis:{r,u,f})require(std::abs(dot(axis,axis)-1.f)<.01f);
    require(dot(cross(r,u),f)>.995f);
    Quat q;
    const float trace=r.x+u.y+f.z;
    if(trace>0) {
        const float s=2.f*std::sqrt(1.f+trace);
        q={(u.z-f.y)/s,(f.x-r.z)/s,(r.y-u.x)/s,.25f*s};
    } else if(r.x>=u.y && r.x>=f.z) {
        const float s=2.f*std::sqrt(1.f+r.x-u.y-f.z);
        q={.25f*s,(r.y+u.x)/s,(r.z+f.x)/s,(u.z-f.y)/s};
    } else if(u.y>=f.z) {
        const float s=2.f*std::sqrt(1.f+u.y-r.x-f.z);
        q={(r.y+u.x)/s,.25f*s,(u.z+f.y)/s,(f.x-r.z)/s};
    } else {
        const float s=2.f*std::sqrt(1.f+f.z-r.x-u.y);
        q={(r.z+f.x)/s,(u.z+f.y)/s,.25f*s,(r.y-u.x)/s};
    }
    const float inv=1.f/std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);
    return {q.x*inv,q.y*inv,q.z*inv,q.w*inv};
}
} // namespace

// Import the geometry and camera pose. The 2005 files store a reference
// to the player's scene graph. They have no live gearbox or solver state.
class StockSave {
public:
    static void apply(const Table& table,Car& car,bool mega) {
        auto controller=table.rows[table.car].data;
        const auto id=controller.word();
        require(!controller.left && id<table.rows.size() && table.rows[id].name=="Geo2112");
        const Node root(table,id);
        require(root.name==(mega?"vaz_2106":"Vaz2110"));
        const auto pos=row(root.transform,12);
        require(std::abs(pos.x)<10000 && std::abs(pos.z)<10000 && std::abs(pos.y)<2000);
        const auto q=rotation(root.transform);
        const auto f=row(root.transform,8);
        const auto r=row(root.transform,0);
        const auto u=row(root.transform,4);
        std::array<Vec3,4> centers;
        std::array<Quat,4> tires;
        unsigned i=0;
        for(auto name:{"SuspFL","SuspFR","SuspRL","SuspRR"}) {
            const auto corner=root.child(table,name);
            const auto hub=corner.child(table,"WheelBase");
            const auto wheel=hub.child(table,"Wheel");
            auto local=multiplyMat4(wheel.transform,hub.transform);
            local=multiplyMat4(local,corner.transform);
            require(length(row(local,12)-car.model.wheel_mount_offsets[i])<.9f);
            const auto world=multiplyMat4(local,root.transform);
            centers[i]=row(world,12);
            tires[i]=rotation(world);
            ++i;
        }
        auto view=table.rows[table.camera].data;
        require(view.word()==id);
        Mat4 camera;
        for(auto& x:camera.m)x=view.real();
        const auto mode=view.word();
        const auto distance=view.real();
        const auto yaw=view.real();
        const auto pitch=view.real();
        const size_t locator=view.word();
        require(mode<=3 && distance>.01f && distance<1000.f && !view.left);
        if(mode==unsigned(CarCamera::Mode::Onboard))require(locator<car.model.onboard_cameras.size());
        require(locator<=car.model.onboard_cameras.size());
        for(int axis:{0,4,8})require(length(row(camera,axis))>.001f);

        car.resetAt(pos,std::atan2(f.x,f.z));
        car.position=car.bodies_[0].position=pos;
        car.body_pitch=-std::asin(std::clamp(f.y,-1.f,1.f));
        car.body_roll=std::atan2(r.y,u.y);
        car.bodies_[0].setRotation(q);
        for(i=0;i<4;++i) {
            auto& wheel=car.bodies_[i+1];
            wheel.position=centers[i];
            wheel.setRotation(tires[i]);
            car.displayed_wheels_[i]=wheel;
        }
        auto& cam=car.camera;
        cam.eye=row(camera,12);
        cam.right=row(camera,0);
        cam.up=row(camera,4);
        cam.forward=row(camera,8);
        cam.mode=CarCamera::Mode(mode);
        cam.locator=locator;
        cam.distance=distance;
        cam.fly_yaw=yaw;
        cam.fly_pitch=pitch;
        if(cam.mode==CarCamera::Mode::Fixed || cam.mode==CarCamera::Mode::Orbit) {
            cam.fly_yaw=std::atan2(cam.forward.x,cam.forward.z);
            cam.fly_pitch=std::asin(std::clamp(cam.forward.y,-1.f,1.f));
        }
        cam.target=cam.eye+cam.forward*distance;
    }
};

bool CEngine::importPosition(const std::filesystem::path& file) {
    if(!player_car_ || !phys_world_)return false;
    try {
        std::ifstream in(file,std::ios::binary|std::ios::ate);
        const auto end=in.tellg();
        require(end>0 && end<=std::streamoff(8388608));
        std::vector<uint8_t> bytes(static_cast<size_t>(end));
        in.seekg(0);
        require(bool(in.read(reinterpret_cast<char*>(bytes.data()),end)));
        Table table({bytes.data(),bytes.size()},entities_.catalog,mega_);
        StockSave::apply(table,*player_car_,mega_);
        traffic_mgr_.duel=false;
        traffic_mgr_.spawnInitialTraffic(player_car_->position,player_car_->yaw,phys_world_.get());
        audio_.reset();
        smoke_sys_.clear();
        render_.clearSkidMarks();
        transfer_={};
        updateSectorLODs(player_car_->camera.eye,0,true);
        const auto view=player_car_->cameraView(fov_x_);
        render_.setCameraAxes(player_car_->camera.eye,view.forward,view.up,view.fov_x,view.z_near,view.z_far);
        return true;
    } catch(const InvalidStock&) { return false; }
}
} // namespace artyshock
