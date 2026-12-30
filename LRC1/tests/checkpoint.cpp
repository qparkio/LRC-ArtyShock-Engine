// Checkpoint validation on both real maps. No GUI or legacy executable needed.
#include "engine/DriveTest.hpp"
#include <windows.h>
#include <iostream>
#include <stdexcept>

using namespace artyshock;
namespace fs=std::filesystem;
namespace {
void require(bool ok,const char* why) {
    if(!ok)throw std::runtime_error(why);
}
struct Temp {
    wchar_t path[MAX_PATH]{};
    Temp(){ require(GetTempFileNameW(L".",L"lrc",0,path)!=0,"temp path"); }
    ~Temp(){ DeleteFileW(path); }
    std::string read() const {
        std::ifstream in(fs::path(path),std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(in),{});
    }
    void write(std::string s) {
        std::ofstream out(fs::path(path),std::ios::binary);
        out<<s;
        out.close();
        require(bool(out),"fixture write");
    }
};

void verify(CEngine& game,std::vector<DriveFrame>& frames) {
    Temp a,b;
    auto save=[&](Temp& file) {
        require(game.savePosition(file.path),"save");
        return file.read();
    };
    auto same=[&](const std::string& reference) {
        auto actual=save(b);
        if(reference!=actual) {
            const auto m=std::mismatch(reference.begin(),reference.end(),actual.begin(),actual.end());
            std::cerr<<"First differing byte "<<(m.first-reference.begin())<<" sizes "
                     <<reference.size()<<" and "<<actual.size()<<"\n";
            throw std::runtime_error("restored state mismatch");
        }
    };
    auto run=[&](size_t from,size_t to) {
        for(size_t i=from;i<to;++i) {
            const auto& f=frames.at(i);
            game.input().setTestInput(f.keys);
            game.tick(f.dt,false);
        }
    };
    game.enableTireSmoke(true);
    const auto& car=game.playerCar();
    const auto spawn=car.position;
    std::ostringstream text;
    text<<std::setprecision(9)<<"LRC1_BOOKMARK_V1 "<<int(game.isMega())<<" "
        <<spawn.x<<" "<<spawn.y<<" "<<spawn.z<<" "<<car.yaw<<"\n";
    const auto initial=save(a);
    require(initial.size()>1000,"short checkpoint");
    size_t cursor=0;
    for(double time:{.75,4.7,6.4,10.5,17.0}) {
        size_t k=cursor;
        while(k<frames.size() && frames[k].time<time)++k;
        require(k+48<frames.size(),"short drive");
        run(cursor,k);
        const auto start=save(a);
        run(k,k+1);
        const auto first=save(b);
        run(k+1,k+48);
        const auto last=save(b);
        require(start!=last,"stopped simulation");
        CarControlState reset;
        reset.reset_car=true;
        game.input().setTestInput(reset);
        game.tick(.1f,false);
        require(game.loadPosition(a.path),"load");
        same(start);
        run(k,k+1);
        same(first);
        run(k+1,k+48);
        same(last);
        std::cout<<"Checkpoint "<<time<<" s, "<<start.size()
                 <<" bytes, 48 more steps, speed "<<car.hud.speed_kmh<<"\n";
        cursor=k+48;
    }
    const auto good=save(a);
    auto reject=[&](const std::string& input) {
        a.write(input);
        require(!game.loadPosition(a.path),"bad save accepted");
        same(good);
        require(!game.importPosition(a.path),"non-stock save imported");
        same(good);
    };
    reject("");
    reject(good.substr(0,good.size()-1));
    auto bad=good;
    bad[bad.size()/2]^=1;
    reject(bad);
    // Also reject a wrong demo or unexpected tail with a valid checksum.
    auto sign=[](std::string value) {
        uint32_t hash=2166136261u;
        for(unsigned char c:value)hash=(hash^c)*16777619u;
        value.append(reinterpret_cast<const char*>(&hash),4);
        return value;
    };
    bad=good.substr(0,good.size()-4);
    reject(sign(bad+"extra"));
    bad.at(std::string("LRC1_DRIVE_V2").size())^=1;
    reject(sign(bad));
    reject("LRC1_BOOKMARK_V1 0 nan 1 1 0\n");
    a.write(text.str());
    require(game.loadPosition(a.path),"old text bookmark");
    require(spawn.x==car.position.x && spawn.y==car.position.y && spawn.z==car.position.z,
            "old locator position");
    if(!game.isMega()) {
        CarControlState duel;
        duel.toggle_duel=true;
        game.input().setTestInput(duel);
        game.tick(.016f,false);
        run(0,100);
        require(game.traffic().opponent()!=nullptr,"rival");
        const auto duelStart=save(a);
        run(100,182);
        const auto duelEnd=save(b);
        game.input().setTestInput(duel);
        game.tick(.016f,false);
        require(game.loadPosition(a.path),"duel save");
        same(duelStart);
        run(100,182);
        same(duelEnd);
    }
    a.write(initial);
    require(game.loadPosition(a.path),"reload first frame");
    same(initial);
}
}
int main(int argc,char** argv) {
    try {
        CEngine engine;
        require(argc==3 && engine.initialize(nullptr,argv[1],true,true),"engine initialization");
        std::ifstream in(argv[2]);
        std::vector<DriveFrame> frames;
        require(readDriveInputs(in,frames),"test inputs");
        verify(engine,frames);
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<e.what()<<"\n";
        return 1;
    }
}
