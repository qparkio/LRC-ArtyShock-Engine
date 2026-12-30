// Headless integration test. Run once per demo, with the demo folder as argv[1].
#include "engine/Engine.hpp"
#include <windows.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

using namespace artyshock;

namespace {
void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

float distanceXZ(const Vec3& a, const Vec3& b) {
    return std::hypot(a.x - b.x, a.z - b.z);
}

struct Bookmark {
    wchar_t file[MAX_PATH]{};
    Bookmark() {
        // With uUnique=0 Windows reserves a new file, even under parallel CTest.
        require(GetTempFileNameW(L".", L"lrc", 0, file) != 0, "cannot create test bookmark");
    }
    ~Bookmark() { DeleteFileW(file); }
};

void drive(CEngine& engine) {
    CarSuspension axle;
    CarWheel left, right;
    left.prev_compression = left.compression = .1f;
    right.compression = .1f;
    require(axle.normalForce(left,right,.01f,1000.f)==0.f,"airborne tyre carries load");
    left.grounded = true;
    require(std::abs(axle.normalForce(left,right,.01f,1000.f)-3000.f)<.01f,"spring load");
    right.compression=0.f;
    require(std::abs(axle.normalForce(left,right,.01f,1000.f)-4500.f)<.01f,"anti-roll load");
    left.prev_compression=.2f;
    require(axle.normalForce(left,right,.01f,1000.f)==0.f,"negative contact force");
    const auto& physics=engine.physics();
    require(physics.collisionTreeCount()==(engine.isMega()?1:15),"BSP sector count");
    require(physics.geometryAt(3.f)==&physics,"settled geometry");
    if(engine.isMega())require(physics.geometryAt(0)==&physics,"garage opening geometry");
    else {
        require(physics.geometryAt(0)!=&physics && physics.geometryAt(0)->collisionTreeCount()==15,
                "city opening geometry");
        int h,m,l;
        engine.activeLodCounts(h,m,l);
        require(h==0 && m==1 && l==6,"city opening detail");
        const auto& s=engine.sectors();
        require(s.at(0).active_lod==-1 && s.at(1).active_lod==-1 &&
                s.at(2).active_lod==2 && s.at(3).active_lod==2 &&
                s.at(14).active_lod==1,"first seven attached sectors");
    }
    const auto* font=engine.render().systemFont();
    if(engine.isMega())require(font && font->size==30 && font->width==512 && font->height==128 &&
                               font->glyphs['S'].x0==335.5f && font->glyphs['0'].width==12,"MEGA startup font");
    auto& car = engine.playerCar();
    require(car.damage.parts.size()==(engine.isMega()?40:0),"stock damage spheres");
    for(const auto& part:car.damage.parts)
        require(part.level==0 && part.radius>0,"pristine garage body");
    auto meshLevel=[&](const std::string& name) {
        for(size_t i=0;i<car.damage.parts.size();++i)
            if(car.damage.parts[i].name==name)return car.damage.mesh(int(i));
        return -1;
    };
    const Vec3 start = car.position;
    float yaw = car.yaw;
    require(engine.isMega() ?
        distanceXZ(start,{-42.0144f,0,28.154f}) < .01f && std::abs(yaw)<.001f :
        distanceXZ(start,{260,0,640}) < .01f && std::abs(yaw-.6f)<.001f, "map locator");
    require(!engine.traffic().opponent(),"unrequested race on startup");
    auto run = [&](int frames, CarControlState keys = {}) {
        engine.input().setTestInput(keys);
        for (int i = 0; i < frames; ++i) engine.tick(1.0f / 60.0f, false);
    };
    auto checkContact = [&]() {
        for (int i = 0; i < 4; ++i) {
            const auto& wheel = car.wheel(i);
            const auto m = car.wheelWorldMatrix(i);
            require(wheel.grounded && wheel.normal_load > 0, "unloaded wheel at rest");
            require(std::abs(m.m[13] - wheel.tire.outer_radius - wheel.contact_point.y) < .02f,
                    "wheel height does not match suspension contact");
        }
    };

    // 2.2 s after activation, before any throttle. Both start in N.
    // The parking car falls from the locator, rotates and rolls backwards.
    run(132);
    auto checkStart=[&]() {
        require(car.hud.gear==1 && car.hud.rpm<1.f,"startup selector and starter");
        if(engine.isMega()) {
            for(const auto* name:{"stock_bumperf","stock_bumperb","stock_radiatorgrill","def_front","def_dno",
                                  "def_doorbl","def_hood","def_quarterpanelfl","def_quarterpanelbl","def_quarterpanelfr"})
                require(meshLevel(name)==2,"crushed stock part");
            for(const auto* name:{"def_interior","def_headlights","def_back","stock_stuff"})
                require(meshLevel(name)==1,"dented stock part");
            require(meshLevel("def_doorfl")==0 && meshLevel("def_quarterpanelbr")==0,"intact stock part");
            require(distanceXZ({-42.70f,0,25.701f},car.position)<.05f &&
                    std::abs(car.position.y-.510f)<.01f && std::abs(car.yaw-.2495f)<.002f &&
                    std::abs(car.forward_speed+.77f)<.07f,"garage landing");
        } else {
            require(distanceXZ(start,car.position)<.01f && std::abs(car.yaw-.59335f)<.001f &&
                    std::abs(car.position.y-.5863f)<.005f && car.hud.speed_kmh<.01f,"lawn landing");
            int h,m,l;
            engine.activeLodCounts(h,m,l);
            if(engine.elapsedTime()<2.5)
                require(h==0 && m==3 && l==6,"Frunze transfer in progress");
            else require(h==0 && m==4 && l==4,"Frunze sector detail");
        }
        checkContact();
    };
    checkStart();
    yaw=car.yaw;

    CarControlState gas{}, brake{}, down{}, reset{};
    gas.throttle = brake.brake = 1;
    down.shift_down = reset.reset_car = true;
    auto clearLane = [&]() {
        if (engine.isMega()) return;
        CarControlState road{};
        road.road_start = true;
        run(1,road);
        require(distanceXZ(start,car.position)>60 && !engine.traffic().opponent(),"road start");
        yaw = car.yaw;
        run(30);
        checkContact();
    };
    if (!engine.isMega()) {
        // The archive places the car on the lawn, facing a concrete obstruction.
        float impact=0;
        for (int i=0;i<240;++i) {
            run(1,gas);
            impact=std::max(impact,car.collision_impact_speed);
        }
        const float distance=distanceXZ(start,car.position);
        require(impact>1 && distance>4 && distance<7 && car.hud.speed_kmh<2,
                "Frunze lawn barrier collision");
        run(1,reset);
        clearLane();
    }
    engine.render().clearSkidMarks();
    for (int i = 0; i < 210; ++i) {
        run(1,gas);
        for (int j=0;j<4;++j) {
            const auto& tire=car.wheel(j);
            require(tire.in_slip==(tire.grounded && tire.slip_speed>.3f),"contact slip threshold");
            require(tire.trace_opacity>=0 && tire.trace_opacity<=1,"tread opacity");
        }
    }
    // A front-wheel-drive launch leaves rubber on the driven pair. Low
    // residual slip after the upshift must no longer darken the surface.
    for(int j=0;j<4;++j) {
        const auto marks=engine.render().skidCount(j);
        require(j<2 ? marks>40 && marks<80 : marks==0,"launch tread on wrong axle");
        require(!car.wheel(j).has_prev_skid || car.wheel(j).trace_opacity==0,"continued launch mark");
    }
    std::printf("Drive x=%g z=%g yaw=%g speed=%g\n",car.position.x,car.position.z,car.yaw,car.hud.speed_kmh);
    const float speed = car.hud.speed_kmh;
    require(speed>29 && speed<37 && car.forward_speed>8 && std::abs(car.yaw-yaw)<.02f &&
            car.hud.gear==3,"acceleration, upshift or steering");

    // Holding down first brakes, then engages reverse once the car stops.
    int stopped=0;
    for (;stopped<120 && car.hud.speed_kmh>.25f;++stopped) run(1,brake);
    require(stopped>45 && stopped<110 && car.hud.gear==2,"braking to first");
    checkContact();
    Bookmark bookmark;
    const Vec3 saved=car.position;
    const float heading=car.yaw;
    require(engine.savePosition(bookmark.file),"savePosition");
    run(65,brake);
    require(car.hud.gear==0 && car.forward_speed< -2 && distanceXZ(saved,car.position)>1,
            "automatic reverse");
    run(90,gas);
    require(car.hud.gear==2 && car.forward_speed>.3f,"return to drive");

    run(1, reset);
    run(131);
    checkStart();
    run(1,down);
    run(40);
    // In both demos the automatic selector ignores shift buttons. Only
    // the pedals switch out of neutral (reverse is exercised above).
    require(car.hud.gear==1,"manual downshift disturbed automatic neutral");
    CarControlState up{};
    up.shift_up=true;
    run(1,up);
    run(39);
    require(car.hud.gear==1,"manual upshift disturbed automatic neutral");
    require(engine.loadPosition(bookmark.file) && distanceXZ(saved, car.position) < .01f &&
            std::abs(car.position.y - saved.y) < .05f && std::abs(car.yaw - heading) < .001f,
            "bookmark round trip");

    float maxStep = 0;
    if (!engine.isMega()) {
        // The former dead end teleported the rival by ~98 m after ~480 m of driving.
        CarControlState duel{};
        duel.toggle_duel = true;
        run(1, duel);
        const auto* rival = engine.traffic().opponent();
        require(rival && rival->active && rival->preset.geo_entity_name == "Geo_brabus",
                "missing Brabus");
        Vec3 last = rival->position;
        float travelled = 0;
        for (int i = 0; i < 2400; ++i) {
            run(1);
            rival = engine.traffic().opponent();
            require(rival && rival->active, "rival disappeared");
            const float step = distanceXZ(last, rival->position);
            require(step < 2.0f, "rival jumped between lanes");
            maxStep = std::max(maxStep, step);
            travelled += step;
            last = rival->position;
        }
        require(travelled > 500, "rival stalled before first turn");
        run(1,duel);
        require(!engine.traffic().opponent() && distanceXZ(start,car.position)<.05f,"leave duel");
    }

    run(1, reset);
    run(131);
    checkStart();
    yaw=car.yaw;
    CarControlState camera{};
    camera.toggle_camera = true;
    using Mode = CarCamera::Mode;
    std::vector<Mode> sequence;
    if (!engine.isMega()) sequence.push_back(Mode::Chase);
    sequence.push_back(Mode::Orbit);
    if (!engine.isMega()) sequence.insert(sequence.end(),4,Mode::Onboard);
    sequence.push_back(Mode::Fixed);
    if (engine.isMega()) sequence.push_back(Mode::Chase);
    for (Mode mode : sequence) {
        run(1, camera);
        run(1);
        require(car.camera.mode == mode &&
                distanceXZ(car.camera.eye, car.camera.target) > .1f, "camera cycle");
        const auto view=car.cameraView(1.2f);
        require(std::abs(dynamics::length(view.forward)-1)<2.e-6f &&
                std::abs(dynamics::length(view.up)-1)<2.e-6f &&
                std::abs(dynamics::dot(view.forward,view.up))<2.e-6f,"render axes");
        if(mode==Mode::Onboard) {
            require(std::abs(view.fov_x-(car.camera.locator==1 ? 1.53432f : .950022f))<.000001f &&
                    view.z_near==.03f && view.z_far==6000.f,"Geo2112 lens parameters");
            require(std::abs(dynamics::cross(view.up,view.forward).y)<1.e-6f &&
                    dynamics::length(car.camera.forward)<.4f,"camera mount scale or horizon");
        } else {
            require(view.fov_x==1.2f && view.z_near==.3f,"restore exterior view");
        }
    }

    clearLane();
    run(120, gas);
    CarControlState turn = gas;
    turn.steer_right = 1;
    run(20, turn);
    require(car.turnLamp()==1,"first half of turn signal");
    require(car.yaw > yaw + .05f && car.forward_speed > 5, "powered right turn");
    require(engine.smoke().activeCount()==0, "unexpected smoke overlay in original view");
    engine.enableTireSmoke(true);
    turn.handbrake = 1;
    run(14, turn);
    // Cable pressure rises over 300 ms. The unloaded inside wheel
    // locks first during this powered right turn.
    require(car.wheel(2).spin_omega>5 && std::abs(car.wheel(3).spin_omega)<.1f &&
            car.wheel(3).slip_ratio<-.8f, "handbrake pressure or inside wheel lock");
    run(14, turn);
    for (int i=2;i<4;++i)
        require(car.wheel(i).in_slip && std::abs(car.wheel(i).spin_omega)<.02f &&
                car.wheel(i).slip_ratio<-.95f, "rear wheel did not lock");
    require(car.turnLamp()==0,"second half of turn signal");
    require(car.is_skidding && engine.smoke().activeCount()>0, "no smoke during skid");
    require(engine.render().skidCount(2)>0 && engine.render().skidCount(3)>0,"missing rear lock marks");

    car.resetAt({0, .35f, 0}, 0);
    for(const auto& part:car.damage.parts)require(!part.level,"garage body reset");
    if(engine.isMega()) {
        auto& bumper=car.damage.parts.front();
        car.damage.hit(bumper.center,1.f);
        require(bumper.level==0,"light contact");
        car.damage.hit(bumper.center,-1.01f);
        require(bumper.level==1,"first impact");
        car.damage.hit(bumper.center,2.f);
        car.damage.hit(bumper.center,3.f);
        require(bumper.level==2,"limited damage");
        car.damage.reset();
    }
    require(!car.collideWithTrafficCar({0, .65f, 4.51f}, 0, .94f, 2.45f, {}) &&
             car.collideWithTrafficCar({0, .65f, 4.40f}, 0, .94f, 2.45f, {}) &&
             std::abs(car.position.z + .1f) < .001f, "bumper contact");
    std::printf("%s: %.2f km/h after 3.5 s, largest rival step %.3f m\n",
                engine.isMega() ? "MEGA" : "Frunze", speed, maxStep);
}
} // namespace

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    CEngine engine;
    try {
        require(engine.initialize(nullptr, argv[1], true, true) && engine.ready(), "initialization");
        drive(engine);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "drive: %s (frame %llu)\n", e.what(),
                     static_cast<unsigned long long>(engine.frameCount()));
        engine.shutdown();
        return 1;
    }
    engine.shutdown();
    return 0;
}
