#include "engine/InputDInput.hpp"
#include "engine/AudioDSound.hpp"
#include "car/Car.hpp"
#include <windows.h>
#include <mmsystem.h>
#include <dsound.h>
#include <iostream>
#include <fstream>
#include <cmath>
#include <map>
using namespace artyshock;
int checks = 0;
#define CHECK(test) do { if (!(test)) { std::cerr << "FAIL " << __LINE__ << " " #test << std::endl; return 1; } ++checks; } while (0)
int main(int argc, char **argv){
 if(argc < 2) return 2;
 const bool ds = argc > 2;
 std::filesystem::path path(argv[1]);
 const bool frunze = path.filename() == "Original_Frunze";
 InputDInput in;
 auto settings = path / "settings.bin";
 CHECK(in.loadSettings(settings));
 std::cout << path << " screen=" << in.displayWidth() << "x" << in.displayHeight() << " volume=" << in.masterVolume() << " sections=" << in.sections().size() << std::endl;
 CHECK(in.displayWidth() == (frunze?1920:800)); CHECK(in.displayHeight() == (frunze?1080:600));
 CHECK(in.masterVolume() == (frunze?1.f:.1f)); CHECK(in.sections().size()==6);
 DeviceSample s{};
 auto key=[&](int k, bool fly=false) { s={}; in.applySample(s,fly); s.keys[k]=true; in.applySample(s,fly); return in.controlState();};
 CHECK(key(VK_UP).throttle==1); CHECK(key(VK_DOWN).brake==1);
 CHECK(key(VK_LEFT).steer_left==1); CHECK(key(VK_RIGHT).steer_right==1);
 CHECK(key(VK_SPACE).handbrake==1); CHECK(key(VK_F2).reset_car);
 CHECK(key(VK_F3).toggle_duel); CHECK(key(VK_F4).road_start);
 CHECK(key(VK_F5).save); in.applySample(s); CHECK(!in.controlState().save);
 CHECK(key(VK_F9).load); CHECK(key(VK_F1).toggle_recording);
 CHECK(key('A').shift_up); CHECK(!in.controlState().steer_left); CHECK(key('Z').shift_down);
 CHECK(key('C').toggle_wireframe); CHECK(!in.controlState().toggle_camera);
 CHECK(key('E').toggle_camera); CHECK(!in.controlState().shift_up);
 CHECK(key('R').reset_car); CHECK(key('P').signal_right); CHECK(key('O').signal_left);
 CHECK(key('L').toggle_lights); CHECK(key(VK_ESCAPE).exit_game);
 CHECK(key('Q').shift_down); CHECK(key(VK_SHIFT).shift_up); CHECK(key(VK_CONTROL).shift_down);
 CHECK(key('A',true).fly_right==-1); CHECK(!in.controlState().shift_up);
 CHECK(!key('R',true).reset_car);
 s={}; s.has_joystick=true; s.axes={-1000,1000,1000}; in.applySample(s);
 CHECK(in.controlState().steer_left==1 && !in.controlState().steer_right && !in.controlState().brake && !in.controlState().throttle);
 s.axes={1000,-1000,0}; in.applySample(s);
 CHECK(in.controlState().steer_right==1 && !in.controlState().steer_left && in.controlState().brake==1 && in.controlState().throttle==.5f);
 s.axes={25,1000,-1000}; s.buttons=1; in.applySample(s);
 CHECK(!in.controlState().steer_right && !in.controlState().steer_left && !in.controlState().brake && in.controlState().throttle==1 && in.controlState().shift_up);
 in.applySample(s); CHECK(!in.controlState().shift_up);
 s.buttons=6; in.applySample(s); CHECK(in.controlState().shift_down && in.controlState().handbrake==1);
 in.poll(false); CHECK(in.controlState().handbrake==0 && !in.controlState().shift_down);
 CarControlState scripted{}; scripted.throttle=.75f; in.setTestInput(scripted); in.poll(false); CHECK(in.controlState().throttle==.75f); in.clearTestInput(); in.poll(false); CHECK(in.controlState().throttle==0);
 AudioDSound audio;
 if(!audio.initialize(ds ? GetDesktopWindow() : nullptr)){std::cout << "No DirectSound device" << std::endl;return 3;}
 audio.setMasterVolume(0.f);
 ResPack p;
 std::string err;
 CHECK(p.loadFromFile(path/"pc/sm2/ctxGlob.pak",&err));
 std::map<std::string, Ptr<ResSound>> banks;
 size_t count=0;
 for(const auto& r:p.resources()) if (r.type==ResourceType::ResSound){
  auto b=audio.registerSoundBank(r); banks[b->name]=b;
  CHECK(b->bits_per_sample==16 && b->sample_rate==44100 && b->block_align==2);
  count+=b->variants.size();
  CHECK(b->volume==1.f && b->min_distance==4.f && b->interval==1.f);
  CHECK(b->looping==(b->name!="GearShift" && b->name!="Collision"));
  for(size_t i=0;i<4;i++)CHECK(b->choose(unsigned(i)*8192+2048)==(b->variants.size()==1?0:i));
  for(size_t i=0;i<b->variants.size();++i)CHECK(b->duration(i)>0);
 }
 CHECK(count==20 && audio.bankCount()==11);
 CHECK(audio.bufferCount()==(ds?40:0));
 if(ds)CHECK(audio.listenerReady() && audio.spatialCount()==40);
 std::cout<<"banks="<<audio.bankCount()<<" variants="<<count<<" buffers="<<audio.bufferCount()
          <<" spatial="<<audio.spatialCount()<<"\n";
 CHECK(VehicleMix::attenuation(1)==0 && VehicleMix::attenuation(0)==-10000);
 CHECK(VehicleMix::attenuation(.5f)==-1505);
 CHECK(VehicleMix::attenuation(.1f)<=-4999);
 CHECK(VehicleMix::rate(44100,0.f,false)==21168);
 CHECK(VehicleMix::rate(44100,0.f,true)==17640);
 CHECK(VehicleMix::rate(44100,2500,false)==44100);
 CHECK(VehicleMix::tireGain(.3f)==0.f && VehicleMix::tireGain(.32f)>.5f);
 CHECK(VehicleMix::tireGain(4.f)==1.f && VehicleMix::tireGain(12.f)==1.f);
 std::string names[8]={"GearR","GearN","Gear1","Gear2","Gear3","Gear4","Gear5","Gear6"};
 Car car;
 car.resetAt({4,.5f,-3},.3f);
 car.hud.rpm=0.f;
 audio.updateVehicle(car,.01f);
 CHECK(audio.engineBankName()=="GearN" && audio.mix().frequency==21168);
 car.hud.gear=2;
 car.hud.rpm=2500;
 audio.updateVehicle(car,.02f);
 CHECK(audio.engineBankName()=="GearN" && audio.mix().frequency==21168);
 audio.updateVehicle(car,.04f);
 CHECK(audio.engineBankName()=="GearN" && audio.mix().frequency==44100);
 for(int i=0;i<8;++i) {
  car.hud.rpm=3200;
  car.sound_cues={{Car::SoundCue::Gear,i,3200,car.position}};
  audio.updateVehicle(car,.01f);
  car.sound_cues.clear();
  CHECK(audio.engineBankName()==names[i]);
  CHECK(audio.mix().frequency==56448);
  if(ds) {
   auto* b=banks.at(names[i])->buffer(0);
   CHECK(b!=nullptr);
   DWORD freq=0,status=0; LONG volume=0;
   CHECK(SUCCEEDED(b->GetFrequency(&freq))); CHECK(SUCCEEDED(b->GetVolume(&volume)));
   CHECK(SUCCEEDED(b->GetStatus(&status)));
   std::cout<<names[i]<<" rate="<<freq<<" gain="<<volume<<" status="<<status<<"\n";
   CHECK(freq==audio.mix().frequency && status&DSBSTATUS_PLAYING);
   CHECK(volume==DSBVOLUME_MIN);
   if(i>0) {
    CHECK(SUCCEEDED(banks.at(names[i-1])->buffer(0)->GetStatus(&status)));
    CHECK(!(status&DSBSTATUS_PLAYING));
   }
   auto* spatial=banks.at(names[i])->channels.at(0).spatial;
   D3DVECTOR pos{}; float radius=0;
   CHECK(spatial && SUCCEEDED(spatial->GetPosition(&pos)));
   CHECK(pos.x==car.position.x && pos.y==car.position.y && pos.z==car.position.z);
   CHECK(SUCCEEDED(spatial->GetMinDistance(&radius)) && radius==4.f);
  }
 }
 for(int i=0;i<4;i++) {
  car.wheelMut(i).grounded=true;
  car.wheelMut(i).slip_speed=1.f+float(i);
 }
 audio.updateVehicle(car,.01f);
 for(const auto& v:audio.mix().tires)CHECK(v.playing==-1 && v.queued>=0);
 audio.updateVehicle(car,.01f);
 for(size_t i=0;i<4;++i) {
  const auto& v=audio.mix().tires[i];
  CHECK(v.starts==1 && v.playing>=0 && v.playing<4);
  CHECK(v.gain==VehicleMix::tireGain(float(i)+1.f));
  if(ds) {
   DWORD status=0;
   auto* b=banks.at("Skid")->buffer(v.playing,i);
   CHECK(b && SUCCEEDED(b->GetStatus(&status)) && status&DSBSTATUS_PLAYING);
  }
  car.wheelMut(int(i)).grounded=false;
 }
 audio.updateVehicle(car,.01f);
 for(const auto& v:audio.mix().tires)CHECK(v.playing==-1 && v.queued==-1);
 car.impactSound({5,0,0},{1,0,0});
 CHECK(car.sound_cues.empty());
 for(int i=0;i<6;++i)car.impactSound({-6,0,0},{1,0,0});
 car.sound_cues.push_back({Car::SoundCue::Shift,0,0,car.position});
 car.sound_cues.push_back({Car::SoundCue::Shift,0,0,car.position});
 audio.updateVehicle(car,.01f);
 CHECK(audio.mix().shift.starts==1);
 for(const auto& voice:audio.mix().impacts)CHECK(voice.starts==1 && voice.playing>=0);
 banks.clear(); audio.shutdown(); CHECK(!audio.deviceReady() && audio.bankCount()==0 && audio.engineBankName().empty());
 std::cout<<"checks="<<checks<<" PASS\n";
}
