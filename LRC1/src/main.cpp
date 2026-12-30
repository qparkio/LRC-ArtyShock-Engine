#include "core/TypeRegistry.hpp"
#include "engine/Engine.hpp"
#include "engine/VideoCapture.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <string>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <shellapi.h>
#include "engine/FrameCompare.hpp"
#include "engine/DriveTest.hpp"
#include <chrono>
#include <fstream>
#endif

using namespace artyshock;

namespace {

int runHeadlessVerify(const std::filesystem::path& game_root) {
    // Do not let the auto-discovery used for interactive launch select a sibling demo.
    const auto pc = game_root / "pc";
    const auto sm2 = pc / "sm2";
    for (const auto& file : {pc / "startup.pak", sm2 / "startup.pak",
                            sm2 / "ctxGlob.pak", sm2 / "ctxLevel1.pak"}) {
        if (!std::filesystem::is_regular_file(file)) {
            std::cerr << "Missing required archive: " << file << "\n";
            return 2;
        }
    }
    const bool frunze = std::filesystem::is_regular_file(sm2 / "Frunze_nab_loc_01_H.pak");
    const bool mega = std::filesystem::is_regular_file(sm2 / "mega_loc_01_H.pak");
    if (frunze == mega) {
        std::cerr << "Expected one supported SM2 map in " << sm2 << "\n";
        return 2;
    }
    CEngine engine;
    if (!engine.initialize(nullptr, game_root, true)) {
        std::cerr << "Engine initialization failed for: " << game_root << "\n";
        return 1;
    }

    for (int i = 0; i < 45; ++i) {
        engine.tick(1.0f / 60.0f, false);
    }

    int lod_h = 0, lod_m = 0, lod_l = 0;
    engine.activeLodCounts(lod_h, lod_m, lod_l);


    std::cout << "LRC1 reconstruction / CPU data and simulation smoke test\n"
              << "  Registered type names:      " << TypeRegistry::instance().all().size() << "\n"
              << "  C++ factories available:     " << TypeRegistry::instance().factoryCount() << "\n"
              << "  Loaded .pak archives:        " << engine.loadedPacks().size() << "\n"
              << "  Decoded 21.2 3D scenes:      " << engine.decodedGeoCount() << "\n"
              << "  Instanced states.bin nodes:  " << engine.instancedWorldNodes() << "\n"
              << "  World 3D triangles loaded:   " << engine.totalWorldTriangles() << "\n"
              << "  Road collision triangles:    " << engine.physics().roadTriangleCount() << "\n"
              << "  3D Wall collision triangles: " << engine.physics().wallTriangleCount() << "\n"
              << "  Textures & lightmaps loaded: " << engine.render().textureCount() << "\n"
              << "  tech.bin state pool objects: " << engine.render().techBinStateCount() << "\n"
              << "  ResTech techniques (.shbin): " << engine.render().techniqueCount()
              << " (" << engine.render().uniquePermutationCount() << " unique permutations, "
              << engine.render().compiledShaderCount() << " VS/PS bytecode blocks)\n"
              << "  Direct3D, HDR, DirectSound:  not tested (headless)\n"
              << "  Sound banks loaded:          " << engine.audio().bankCount() << "\n"
              << "  City LOD sectors (_H/_M/_L): " << engine.sectorCount()
              << " (active H=" << lod_h << ", M=" << lod_m << ", L=" << lod_l << ")\n"
              << "  Car2112 states.bin params:   " << (engine.playerCar().loaded_authentic_params ? "Loaded" : "Default")
              << " (mass=" << engine.playerCar().model.chassis.mass << " kg, torque="
              << engine.playerCar().model.driveline.engine.max_torque << " Nm)\n"
              << "  AI Traffic & Signals (.rff): " << engine.traffic().laneCount() << " lanes, "
              << engine.traffic().intersectionCount() << " intersections, "
              << engine.traffic().trafficLightPostCount() << " signal posts, "
              << engine.traffic().activeCarCount() << " live 3D cars\n"
              << "  Optional opponent presets:   " << engine.traffic().opponentPresetCount() << "\n"
              << "  Player Car pos after 45f:    (" << engine.playerCar().position.x << ", "
                                                    << engine.playerCar().position.y << ", "
                                                    << engine.playerCar().position.z << ")\n"
              << "  Sim frames ticked:           " << engine.frameCount() << "\n";

    const auto& pos = engine.playerCar().position;
    const bool ok = engine.frameCount() == 45 && engine.sectorCount() == (frunze ? 15u : 1u) &&
        engine.decodedGeoCount() > 0 && engine.instancedWorldNodes() > 0 &&
        engine.physics().roadTriangleCount() > 0 && engine.physics().wallTriangleCount() > 0 &&
        engine.render().techBinStateCount() > 0 && engine.render().compiledShaderCount() > 0 &&
        engine.render().textureCount() > 0 && engine.audio().bankCount() > 0 &&
        engine.playerCar().loaded_authentic_params &&
        std::isfinite(pos.x) && std::isfinite(pos.y) && std::isfinite(pos.z) &&
        (!frunze || (engine.traffic().laneCount() > 0 && engine.traffic().activeCarCount() > 0));
    engine.shutdown();
    if (!ok) {
        std::cerr << "Required scene or simulation checks failed.\n";
        return 3;
    }
    std::cout << "CPU smoke test passed. Rendering and game fidelity are outside this test.\n";
    return 0;
}

} // namespace

#ifdef _WIN32
static bool g_active = true;
static bool g_quit = false;

LRESULT CALLBACK LadaWndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    switch (msg) {
    case WM_ACTIVATE:
        g_active = (LOWORD(wp) != WA_INACTIVE);
        return 0;
    case WM_KEYDOWN:
        if (wp == VK_ESCAPE) {
            g_quit = true;
            PostQuitMessage(0);
            return 0;
        }
        return 0;
    case WM_CLOSE:
    case WM_DESTROY:
        g_quit = true;
        PostQuitMessage(0);
        return 0;
    default:
        return DefWindowProcW(hwnd, msg, wp, lp);
    }
}
#endif

namespace fs=std::filesystem;
static fs::path executableFolder() {
    std::wstring path(32768,0);
    DWORD n=GetModuleFileNameW(nullptr,path.data(),DWORD(path.size()));
    path.resize(n);
    return fs::path(path).parent_path();
}
static fs::path dataFolder() {
    const auto base=executableFolder();
    for (auto p=base;!p.empty();p=p.parent_path()) {
        auto candidate=p/"Data"/LRC_DEMO;
        if(fs::is_regular_file(candidate/"pc"/"sm2"/"ctxGlob.pak"))return candidate;
        if(p==p.root_path() || p==base.parent_path().parent_path())break;
    }
    return base/"Data"/LRC_DEMO;
}
static bool writeBmp(const fs::path& path, RenderD3D9& graphics) {
    std::vector<uint8_t> pixels;
    if (!graphics.readFrame(pixels))return false;
    BITMAPFILEHEADER f{}; BITMAPINFOHEADER i{};
    f.bfType=0x4d42;
    f.bfOffBits=sizeof(f)+sizeof(i);
    f.bfSize=f.bfOffBits+DWORD(pixels.size());
    i.biSize=sizeof(i);i.biWidth=graphics.width();i.biHeight=-LONG(graphics.height());
    i.biPlanes=1;i.biBitCount=32;
    std::ofstream out(path,std::ios::binary);
    out.write(reinterpret_cast<const char*>(&f),sizeof(f));
    out.write(reinterpret_cast<const char*>(&i),sizeof(i));
    out.write(reinterpret_cast<const char*>(pixels.data()),pixels.size());
    return bool(out);
}
static int run(const std::vector<std::wstring>& args) {
    const bool loadOriginal=args.size()>1 && args[1]==L"--import-save";
    if(loadOriginal && args.size()!=3)return 2;
    const bool drive=args.size()>1 && args[1]==L"--drive-test";
    const bool cpu=drive && args.size()==5 && args[4]==L"--cpu";
    if (drive && args.size()!=4 && !cpu)return 2;
    const bool test=drive || (args.size()>1 && args[1]==L"--render-test");
    const bool verify=args.size()>1 && args[1]==L"--verify";
    if (verify && args.size()!=3)return 2;
    if (test && !drive && (args.size()<3 || args.size()>4))return 2;
    fs::path root=verify?fs::path(args[2]):test && !drive && args.size()==4?fs::path(args[3]):dataFolder();
    if(verify) return runHeadlessVerify(root);
    fs::path output=test?fs::path(args[drive?3:2]):executableFolder()/"User"/LRC_DEMO;
    if(test)fs::create_directories(output);
    if(!fs::is_regular_file(root/"pc/sm2/ctxGlob.pak")){
        if(!test)MessageBoxW(nullptr,(L"Missing demo data in\n"+root.wstring()).c_str(),L"LRC1",MB_ICONERROR);
        return 2;
    }
    InputDInput settings;
    settings.loadSettings(root/"settings.bin");
    SetProcessDPIAware();
    HINSTANCE inst=GetModuleHandleW(nullptr);
    WNDCLASSW wc{};
    wc.style=CS_HREDRAW | CS_VREDRAW; wc.lpfnWndProc=LadaWndProc;
    wc.hInstance=inst; wc.hCursor=LoadCursorW(nullptr,MAKEINTRESOURCEW(32512));
    wc.hbrBackground=static_cast<HBRUSH>(GetStockObject(BLACK_BRUSH));
    wc.lpszClassName=L"LRC1Demo"; RegisterClassW(&wc);
    auto style=test?WS_POPUP:WS_OVERLAPPEDWINDOW;
    RECT work{};
    SystemParametersInfoW(SPI_GETWORKAREA,0,&work,0);
    int w=test?1280:settings.displayWidth(), h=test?720:settings.displayHeight();
    if(!test){
        double scale=std::min({1.0,(work.right-work.left-26.)/w,(work.bottom-work.top-55.)/h});
        if(scale>.1){w=int(w*scale);h=int(h*scale);}
    }
    RECT r{0,0,w,h}; AdjustWindowRect(&r,style,FALSE);
    HWND hwnd=cpu?nullptr:CreateWindowExW(0,wc.lpszClassName,L"LRC1 | Loading...",style,
        CW_USEDEFAULT,CW_USEDEFAULT,r.right-r.left,r.bottom-r.top,nullptr,nullptr,inst,nullptr);
    if(!cpu && !hwnd)return 1;
    if(!test){ ShowWindow(hwnd,SW_SHOW); UpdateWindow(hwnd); }
    CEngine engine;
    if(!engine.initialize(hwnd,root,true,test)){
        if(!test)MessageBoxW(hwnd,L"Cannot initialize Direct3D 9 or read the demo data. Check Data and run the SDK tests.",L"LRC1",MB_ICONERROR);
        DestroyWindow(hwnd); return 1;
    }
    engine.enableTireSmoke(args.size()==2 && args[1]==L"--tire-smoke");
    if (drive) {
        const int status=runDriveTest(engine,args[2],output,cpu,writeBmp);
        engine.shutdown();
        if (hwnd) DestroyWindow(hwnd);
        return status;
    }
    auto& graphics=engine.render();
    auto& car=engine.playerCar();
    auto& input=engine.input();
    VideoCapture recording;
    std::vector<uint8_t> pixels;
    if(test){
        std::ofstream log(output/"render.log");
        log<<LRC_DEMO<<" "<<graphics.width()<<"x"<<graphics.height()<<" data="<<engine.loadedPacks().size()<<"\n";
        bool ok=true;
        const auto clip=output/("test-"+std::to_string(GetTickCount64())+".avi");
        const bool video=recording.start(clip,graphics.width(),graphics.height());
        log<<"Video initialized="<<video<<std::endl;
        ok=ok && video;
        for(int frame=1;frame<=245;++frame){
            MSG msg{};
            while(PeekMessageW(&msg,nullptr,0,0,PM_REMOVE)){TranslateMessage(&msg);DispatchMessageW(&msg);}
            CarControlState sample{};
            if(frame>135)sample.throttle=1.f;
            input.setTestInput(sample);
            engine.tick(1.f/60.f,false);
            if(frame==15 || frame==135 || frame==245){
                bool shot=writeBmp(output/(std::to_string(frame)+".bmp"),graphics);
                log<<frame<<" capture="<<shot<<" static="<<graphics.staticDraws()<<" moving="<<graphics.movingDraws()
                   <<" errors="<<graphics.errors()<<" speed="<<car.hud.speed_kmh<<" x="<<car.position.x<<" y="<<car.position.y<<" z="<<car.position.z
                   <<" exposure="<<graphics.currentHdrExposure()<<std::endl;
                ok=ok && shot && graphics.staticDraws()>0 && graphics.movingDraws()>0;
                if(frame==135) {
                    const auto refs=dataFolder().parent_path().parent_path()/"docs"/"frames";
                    const std::string name=engine.isMega()?"MEGA":"Frunze";
                    // The garage car coasts before input. In the 2005
                    // recording at 2.25 s it has already moved about 2.5 m.
                    const float speed=car.hud.speed_kmh;
                    const bool pose=engine.isMega()
                        ? speed>2.5f && speed<3.f && std::abs(car.position.z-25.665f)<.03f
                        : speed<.1f && std::abs(car.position.z-640.f)<.03f;
                    if(!pose)log<<"Unexpected initial pose or speed\n";
                    ok=ok && pose;
                    if(!graphics.readFrame(pixels)) ok=false;
                    else for(const char* label : {"2005","SDK"}) {
                        const auto file=refs/(name+"-"+label+".png");
                        if (fs::exists(file)) {
                            if(!compareReference(file,pixels,graphics.width(),graphics.height(),log)) ok=false;
                        } else log<<"Reference not supplied: "<<file.filename().string()<<"\n";
                    }
                }
            }
            if(frame>120 && frame<=180 && frame%2==0 && recording.active()) {
                const bool saved=graphics.readFrame(pixels) && recording.append(pixels);
                ok=ok && saved;
            }
            graphics.present();
        }
        recording.stop();
        ok=ok && !graphics.errors() && car.hud.speed_kmh>4 && fs::is_regular_file(clip) && fs::file_size(clip)>4096;
        engine.shutdown(); DestroyWindow(hwnd); return ok?0:4;
    }
    std::error_code ec;
    fs::create_directories(output,ec);
    const auto bookmark=output/"drive.lrc";
    if(loadOriginal && !engine.importPosition(args[2])) {
        MessageBoxW(hwnd,L"Cannot read the saved car and camera for this demo.",L"LRC1",MB_ICONERROR);
        engine.shutdown();
        DestroyWindow(hwnd);
        return 3;
    }
    std::string notice;
    using Clock=std::chrono::steady_clock;
    auto last=Clock::now();
    float ttl=0, timer=1; double videoClock=0;
    MSG msg{};
    while(!g_quit){
        while(PeekMessageW(&msg,nullptr,0,0,PM_REMOVE)){
            if(msg.message==WM_QUIT)g_quit=true;
            TranslateMessage(&msg); DispatchMessageW(&msg);
        }
        if(g_quit)break;
        if(!g_active || IsIconic(hwnd)){
            engine.audio().setMasterVolume(0);
            Sleep(40);last=Clock::now();
            continue;
        }
        engine.audio().setMasterVolume(input.masterVolume());
        auto now=Clock::now();
        float dt=std::clamp(std::chrono::duration<float>(now-last).count(),.00001f,1.f);
        last=now;
        engine.tick(dt,true);
        const auto& ctrl=input.controlState();
        if(ctrl.exit_game)g_quit=true;
        if(ctrl.save) {
            notice=engine.savePosition(bookmark)?"Drive saved":"Save failed";
            ttl=2;
        }
        if(ctrl.load) {
            const bool saved=fs::exists(bookmark,ec);
            const bool stock=!saved && fs::exists(output/"save.bin",ec);
            const bool ok=stock ? engine.importPosition(output/"save.bin") :
                engine.loadPosition(saved ? bookmark : output/"position.txt");
            notice=ok ? (stock ? "2005 position loaded" : "Drive loaded") : "Missing or invalid save";
            ttl=2;
            last=Clock::now();
        }
        if(ctrl.toggle_recording){
            if(recording.active()){
                recording.stop();
                notice="Recording saved";
            } else {
                SYSTEMTIME date{};GetLocalTime(&date);
                char name[80]{};
                std::snprintf(name,sizeof(name),"drive-%04u%02u%02u-%02u%02u%02u-%03u.avi",
                    date.wYear,date.wMonth,date.wDay,date.wHour,date.wMinute,date.wSecond,date.wMilliseconds);
                notice=recording.start(output/name,graphics.width(),graphics.height()) ?
                    "Recording started" : "Cannot start recording";
                videoClock=1.0/VideoCapture::fps;
            }
            ttl=2;
        }
        // Capture before Present. Duplicate the most recent image if rendering falls behind.
        if(recording.active()){
            videoClock+=dt;
            const double interval=1.0/VideoCapture::fps;
            if(videoClock>=interval){
                bool ok=graphics.readFrame(pixels);
                while(ok && videoClock>=interval){
                    ok=recording.append(pixels);
                    videoClock-=interval;
                }
                if(!ok){recording.stop();notice="Recording stopped (limit or error)";ttl=3;}
            }
        }
        graphics.present();
        ttl-=dt; timer+=dt;
        if(timer>=.15f){
            timer=0;
            char text[320];
            std::snprintf(text,sizeof(text),"LRC1 | %s | %.0f km/h | %.0f RPM | %s | %s%s%s",
                engine.isMega()?"MEGA":"Frunze",car.hud.speed_kmh,car.hud.rpm,
                car.hud.gearLabel(),car.camera.modeName(),recording.active()?" | REC ":ttl>0?" | ":"",ttl>0?notice.c_str():"");
            SetWindowTextA(hwnd,text);
        }
    }
    recording.stop();
    engine.shutdown();
    DestroyWindow(hwnd);
    return 0;
}

int WINAPI WinMain(HINSTANCE,HINSTANCE,LPSTR,int) {
    int argc=0;
    auto args=CommandLineToArgvW(GetCommandLineW(),&argc);
    if(!args)return 1;
    std::vector<std::wstring> values(args,args+argc);
    LocalFree(args);
    try { return run(values); }
    catch (const std::exception& e) {
        if(values.size()==1) MessageBoxA(nullptr,e.what(),"LRC1",MB_ICONERROR);
        std::cerr<<e.what()<<'\n';
        return 5;
    }
}
