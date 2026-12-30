#pragma once
#include "Engine.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>
#include <set>
#include <sstream>
#include <vector>

namespace artyshock {
// A trace contains only the input timeline. No positions, speed, camera poses
// or reference images enter this path. Tick is shared with the interactive game.
struct DriveFrame {
    double time = 0;
    float dt = 0;
    CarControlState keys{};
    int capture = -1000000;
};

inline bool readDriveInputs(std::istream& in, std::vector<DriveFrame>& result) {
    std::vector<DriveFrame> frames;
    std::string line;
    if (!std::getline(in,line))return false;
    const bool deltas=line=="dt_s,gas,brake,steer,shift,handbrake,camera,shot_ms";
    if (!deltas && line!="time_s,gas,brake,steer,shift,handbrake,camera,shot_ms")return false;
    double last=0;
    std::set<int> shots;
    while (std::getline(in,line)) {
        if (line.empty())continue;
        if (line.size()>256 || frames.size()>=90000 || std::count(line.begin(),line.end(),',')!=7) return false;
        std::istringstream row(line);
        row.imbue(std::locale::classic());
        const auto comma=[&]() { char c; return (row>>c) && c==','; };
        DriveFrame frame;
        auto& k=frame.keys;
        int shift,cam;
        float steer;
        if(!(row>>frame.time) || !comma() || !(row>>k.throttle) || !comma() ||
           !(row>>k.brake) || !comma() || !(row>>steer) || !comma() ||
           !(row>>shift) || !comma() || !(row>>k.handbrake) || !comma() ||
           !(row>>cam) || !comma() || !(row>>frame.capture))return false;
        if(!std::isfinite(frame.time) || frame.time>600. || frame.time<=0.)return false;
        // Preserve the unrounded timer interval for traffic, as well as
        // the accumulated single-precision clock used by the vehicle.
        frame.dt=static_cast<float>(deltas ? frame.time : frame.time-last);
        if(deltas)frame.time=static_cast<float>(last)+Car::vehicleInterval(frame.dt);
        row>>std::ws;
        if (!row.eof() || !(frame.dt>0 && frame.dt<=1.f && (frame.time>last || (deltas && frame.dt==1.f)) && frame.time<=600) ||
            !(std::abs(steer)<=1 && k.throttle>=0 && k.throttle<=1 && k.brake>=0 && k.brake<=1 &&
              k.handbrake>=0 && k.handbrake<=1 && shift>=-1 && shift<=1 && (cam==0 || cam==1))) return false;
        if (frame.capture!=-1000000 && (frame.capture< -600000 || frame.capture>600000 || !shots.insert(frame.capture).second || shots.size()>240))return false;
        k.steer_left=std::max(0.f,-steer);
        k.steer_right=std::max(0.f,steer);
        k.shift_up=shift>0;
        k.shift_down=shift<0;
        k.toggle_camera=cam!=0;
        frames.push_back(frame);
        last=frame.time;
    }
    if(frames.empty() || in.bad())return false;
    result=std::move(frames);
    return true;
}

inline bool readDriveInputs(const std::filesystem::path& path,std::vector<DriveFrame>& frames) {
    std::ifstream in(path);
    return readDriveInputs(in,frames);
}

template<class Capture>
int runDriveTest(CEngine& engine,const std::filesystem::path& input,const std::filesystem::path& out,
                 bool cpu,Capture capture) {
    std::vector<DriveFrame> frames;
    if (!readDriveInputs(input,frames))return 2;
    std::ofstream log(out/"drive.csv");
    if (!log) return 3;
    auto& car=engine.playerCar();
    auto& renderer=engine.render();
    log.imbue(std::locale::classic());
    log<<std::setprecision(10)
       <<"time,x,y,z,yaw,pitch,roll,vx,vy,vz,forward,kmh,rpm,gear,steer,ex,ey,ez,dx,dy,dz,impact,shot_ms,mean_y,mean_s,cones,rods,motor,clutch,shaft,thr,brake,hand,wL,wR,rx,ry,rz,ux,uy,uz,fx,fy,fz,qw,qx,qy,qz,wx,wy,wz,body_x,body_y,body_z,body_vx,body_vy,body_vz";
    for(auto wheel:{"fl","fr","rl","rr"})
        for(auto axis:{"x","y","z","qw","qx","qy","qz","vx","vy","vz","wx","wy","wz"})
            log<<','<<wheel<<'_'<<axis;
    log<<'\n';
    double last=0;
    for (const auto& frame:frames) {
        engine.input().setTestInput(frame.keys);
        engine.tick(frame.dt,false);
        last=frame.time;
        const auto& p=car.position;
        const auto& axes=car.pedalAxes();
        const auto& transmission=car.model.driveline;
        const auto chassis=car.chassisWorldMatrix();
        const auto& v=car.velocity;
        const auto& eye=renderer.viewEye();
        const auto& direction=car.camera.forward; // original controller, before lens normalization
        float x=direction.x,y=direction.y,z=direction.z;
        float len=std::sqrt(x*x+y*y+z*z);
        if (!(len>0 && std::isfinite(len+p.x+p.y+p.z+car.hud.speed_kmh+car.hud.rpm))) return 4;
        log<<last<<','<<p.x<<','<<p.y<<','<<p.z<<','<<car.yaw<<','<<car.body_pitch<<','<<car.body_roll
           <<','<<v.x<<','<<v.y<<','<<v.z<<','<<car.forward_speed<<','<<car.hud.speed_kmh<<','<<car.hud.rpm
           <<','<<car.hud.gear-1<<','<<car.wheel(0).steer_angle<<','<<eye.x<<','<<eye.y<<','<<eye.z
           <<','<<x<<','<<y<<','<<z<<','<<car.collision_impact_speed<<','<<frame.capture
           <<','<<renderer.adaptation().averageY<<','<<renderer.adaptation().averageS
           <<','<<renderer.adaptation().cones<<','<<renderer.adaptation().scotopicScale()
           <<','<<transmission.motor<<','<<transmission.clutch_rate<<','<<transmission.shaft
           <<','<<axes.throttle<<','<<axes.brake<<','<<axes.handbrake<<','<<axes.steer_left<<','<<axes.steer_right;
        for(int i:{0,1,2,4,5,6,8,9,10})log<<','<<chassis.m[i];
        const auto writeVec=[&](Vec3 v){log<<','<<v.x<<','<<v.y<<','<<v.z;};
        const auto writeQuat=[&](Quat q){log<<','<<q.w<<','<<q.x<<','<<q.y<<','<<q.z;};
        writeQuat(car.chassisBody().orientation);
        writeVec(car.chassisBody().omega);
        writeVec(car.chassisBody().position);
        writeVec(car.chassisBody().velocity);
        for(int i=0;i<4;++i) {
            const auto& wheel=car.wheelBody(i);
            writeVec(wheel.position);
            writeQuat(wheel.orientation);
            writeVec(wheel.velocity);
            writeVec(wheel.omega);
        }
        log<<'\n';
        if (!cpu) {
            if (renderer.errors() || !renderer.staticDraws() || !renderer.movingDraws())return 4;
            if (frame.capture!=-1000000 && !capture(out/(std::to_string(frame.capture)+".bmp"),renderer))return 4;
            renderer.present();
        }
    }
    log.close();
    return log ? 0 : 3;
}
} // namespace artyshock
