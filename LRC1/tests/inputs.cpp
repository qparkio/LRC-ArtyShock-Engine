#include "engine/DriveTest.hpp"
#include <iostream>
#include <stdexcept>

using namespace artyshock;
namespace {
void require(bool ok,const char* name) {
    if(!ok)throw std::runtime_error(name);
}
void timeline() {
    const std::string header="dt_s,gas,brake,steer,shift,handbrake,camera,shot_ms\n";
    std::vector<DriveFrame> frames;
    auto parse=[&](const std::string& data) {
        std::istringstream input(data);
        return readDriveInputs(input,frames);
    };
    require(parse(header+"1,0,0,0,0,0,0,-1000000\n.05,1,0,-.8,1,0,1,-500\n.02,0,1,1,-1,.3,0,0"),
            "delta trace");
    require(frames.size()==3 && frames[0].time==0. && frames[1].keys.steer_left==.8f &&
            frames[1].keys.toggle_camera && frames[1].keys.shift_up && frames[1].capture==-500 &&
            frames[2].keys.shift_down && frames[2].keys.handbrake==.3f && frames[2].capture==0,
            "trace values");
    for(auto line:{
        "",".01,1 0,,0,0,0,0,0", ".5,,1,0,0,0,0,0", "nan,0,0,0,0,0,0,1",
        ".01,1,0,-1.01,0,0,0,1",".01,1,0,1,2,0,0,1",".01,1,0,1,0,2,0,1",
        ".01,1,0,1,0,0,-1,1",".01,1,0,1,0,0,0,600001",".01,0,0,0,0,0,0,3a",
        "0,0,0,0,0,0,0,1","1.5,0,0,0,0,0,0,1",".1,0,0,0,0,0,0,4\n.1,0,0,0,0,0,0,4"
    })require(!parse(header+line),"malformed input accepted");
    require(frames.size()==3,"partial trace replaced a valid one");
    auto absolute="time_s"+header.substr(4);
    require(!parse(absolute+".1,0,0,0,0,0,0,-1000000\n.08,0,0,0,0,0,0,-1000000"),"time reversal");
    require(parse(absolute+".1,0,0,0,0,0,0,-1000000\n.15,0,0,0,0,0,0,-1000000") &&
            frames.size()==2 && frames[1].dt==.05f,"absolute trace");
    auto longRun=header;
    for(int i=0;i<240;++i)longRun+=".01,0,0,0,0,0,0,"+std::to_string(i)+"\n";
    require(parse(longRun) && !parse(longRun+".01,0,0,0,0,0,0,240"),"screenshot count");
}
void vision() {
    EyeAdaptation eye;
    eye.reset(false);
    eye.sample(76.689911f,66.420998f,1.f,false);
    require(eye.cones==.01f && eye.rods==0.f,"initial Frunze exposure");
    eye.sample(76.689911f,66.420998f,1.f,false);
    require(std::abs(eye.cones-.007145017f)<2.e-8f && std::abs(eye.rods-.0005310034f)<2.e-8f,
            "Frunze warm-up");
    eye.reset(true);
    require(eye.total()==.01f,"initial garage exposure");
    eye.sample(24.206543f,30.932617f,1.f,true);
    require(std::abs(eye.cones-.01608093f)<2.e-7f && std::abs(eye.rods-.00524037f)<2.e-7f,
            "garage warm-up");
    eye.sample(10.334188f,13.198627f,1.f,true);
    require(std::abs(eye.cones-.02712763f)<2.e-7f && std::abs(eye.total()-.03123941f)<2.e-7f,
            "garage meter");
    const auto last=eye.total();
    eye.sample(0,0,1,true);
    eye.sample(1,1,0,true);
    require(eye.total()==last,"invalid exposure changed history");
}
}
int main() try {
    timeline();
    vision();
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<"\n";
    return 1;
}
