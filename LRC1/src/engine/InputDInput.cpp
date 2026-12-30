#include "InputDInput.hpp"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstring>
#include <fstream>
#include <string_view>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#include <xinput.h>
#endif

namespace artyshock {
namespace {
#ifdef _WIN32
int numberedControl(std::string_view text, std::string_view prefix, int count) {
    if (text.substr(0, prefix.size()) != prefix) return -1;
    int n = -1;
    const auto end = text.data() + text.size();
    auto result = std::from_chars(text.data() + prefix.size(), end, n);
    return result.ec == std::errc{} && result.ptr == end && n >= 0 && n < count ? n : -1;
}

int virtualKey(std::string_view s) {
    if (s.size() == 1 && ((s[0] >= 'A' && s[0] <= 'Z') || (s[0] >= '0' && s[0] <= '9')))
        return s[0];
    const int f = numberedControl(s, "VK_F", 25);
    if (f >= 1) return VK_F1 + f - 1;
    const int n = numberedControl(s, "VK_NUMPAD", 10);
    if (n >= 0) return VK_NUMPAD0 + n;
    static constexpr struct { std::string_view name; int key; } keys[] = {
        {"VK_LEFT",VK_LEFT}, {"VK_RIGHT",VK_RIGHT}, {"VK_UP",VK_UP}, {"VK_DOWN",VK_DOWN},
        {"VK_ESCAPE",VK_ESCAPE}, {"VK_SPACE",VK_SPACE}, {"VK_SHIFT",VK_SHIFT},
        {"VK_CONTROL",VK_CONTROL}, {"VK_RETURN",VK_RETURN}, {"VK_TAB",VK_TAB},
        {"VK_LBUTTON",VK_LBUTTON}, {"VK_RBUTTON",VK_RBUTTON}, {"VK_MENU",VK_MENU}
    };
    for (auto k : keys) if (s == k.name) return k.key;
    return -1;
}

// Prefer XInput so brake and throttle remain independent on an Xbox-compatible pad.
struct XInputApi {
    HMODULE library = nullptr;
    decltype(&XInputGetState) readState = nullptr;
    XInputApi() {
        for (auto dll : {L"xinput1_4.dll", L"xinput9_1_0.dll"}) {
            library = LoadLibraryExW(dll, nullptr, LOAD_LIBRARY_SEARCH_SYSTEM32);
            if (!library) continue;
            auto fn = GetProcAddress(library, "XInputGetState");
            static_assert(sizeof(fn) == sizeof(readState));
            std::memcpy(&readState, &fn, sizeof(fn));
            if (readState) break;
            FreeLibrary(library);
            library = nullptr;
        }
    }
    ~XInputApi() { if (library) FreeLibrary(library); }
};
#endif
} // namespace

InputDInput::InputDInput() { configure(); }

bool InputDInput::loadSettings(const std::filesystem::path& path) {
    sections_.clear();
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    const auto size = file.tellg();
    if (size >= 4 && size <= 1024 * 1024) {
        std::vector<uint8_t> data(static_cast<size_t>(size));
        file.seekg(0);
        if (!file.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(data.size()))
            || !parseSettingsBin(data, sections_)) sections_.clear();
    }
    configure();
    return !sections_.empty();
}

void InputDInput::configure() {
    bindings_.clear();
    has_joy_bindings_ = false;
    state_ = {};
    held_.fill(false);
    width_ = 1280;
    height_ = 720;
    volume_ = 1.f;
    for (const auto& section : sections_) {
        for (const auto& b : section.bindings) {
            if (section.device_name == "display") {
                if (b.action == "width" && b.param_a >= 320 && b.param_a <= 16384) width_ = b.param_a;
                if (b.action == "height" && b.param_a >= 200 && b.param_a <= 16384) height_ = b.param_a;
            }
            if (section.device_name == "sound" && b.action == "volume" && std::isfinite(b.scale))
                volume_ = std::clamp(b.scale, 0.f, 1.f);
        }
    }
#ifdef _WIN32
    static constexpr std::string_view names[] = {
        "carLeft", "carRight", "carThrottle", "carBrake", "carHandBrake",
        "carShiftUP", "carShiftDN", "cameraMode", "newGame", "duel", "roadStart", "save", "load", "movie",
        "wireFrame", "carLights", "carSignalLeft", "carSignalRight", "exit",
        "forward", "backward", "left", "right", "run", "speedUp", "speedDown"
    };
    static_assert(std::size(names) == Count);
    std::array<bool, Count> configured{};
    std::array<bool, 256> claimed{};
    for (const auto& section : sections_) {
        for (const auto& b : section.bindings) {
            const auto found = std::find(std::begin(names), std::end(names), b.action);
            if (found == std::end(names) || !std::isfinite(b.scale)) continue;
            const auto action = static_cast<Action>(found - std::begin(names));
            const auto& control = b.device_control;
            if (section.device_name == "PC") {
                const int key = virtualKey(control);
                if (key < 0) continue;
                bindings_.push_back({action, Binding::Key, key, b.scale});
                configured[action] = true;
                if (action < Forward) claimed[key] = true;
            } else if (section.device_name == "PC_Joy") {
                const int button = numberedControl(control, "J_BUTTON", 32);
                if (button >= 0) {
                    bindings_.push_back({action, Binding::Button, button, b.scale});
                } else if (control.size() == 7 && control.compare(0, 6, "J_AXE_") == 0 &&
                           control[6] >= 'X' && control[6] <= 'Z' && b.param_a != b.param_b) {
                    float start = float(b.param_a), end = float(b.param_b);
                    // Both demos encode the same -100 tolerance on *both* halves of X.
                    if ((action == Left || action == Right) && start == -100.f && end > 0) start = 100.f;
                    bindings_.push_back({action, Binding::Axis, control[6] - 'X', b.scale, start, end});
                } else continue;
                has_joy_bindings_ = true;
            }
        }
    }

    auto fallback = [&](Action a, int key, bool alias = false) {
        if ((!configured[a] || alias) && (a >= Forward || !claimed[key]))
            bindings_.push_back({a, Binding::Key, key});
    };
    fallback(Left,VK_LEFT); fallback(Right,VK_RIGHT);
    fallback(Gas,VK_UP); fallback(Brake,VK_DOWN); fallback(Handbrake,VK_SPACE);
    fallback(Save,VK_F5); fallback(Load,VK_F9); fallback(Movie,VK_F1); fallback(Exit,VK_ESCAPE);
    fallback(Reset,VK_F2); fallback(Duel,VK_F3); fallback(RoadStart,VK_F4);
    // On the original layout A shifts up, E changes the camera and C selects wireframe.
    fallback(Left,'A',true); fallback(Right,'D',true);
    fallback(Gas,'W',true); fallback(Brake,'S',true);
    fallback(ShiftUp,'E',true); fallback(ShiftDown,'Q',true);
    fallback(ShiftUp,VK_SHIFT,true); fallback(ShiftDown,VK_CONTROL,true);
    fallback(Camera,'C',true); fallback(Reset,'R',true);
    fallback(Forward,'W'); fallback(Backward,'S'); fallback(StrafeLeft,'A'); fallback(StrafeRight,'D');
#endif
}

void InputDInput::sampleJoystick(DeviceSample& sample) {
#ifdef _WIN32
    static const XInputApi api;
    const auto now = GetTickCount64();
    const bool scan = now >= next_scan_ms_;
    if (scan) next_scan_ms_ = now + 2000;
    if (api.readState && (xinput_id_ >= 0 || scan)) {
        for (int i = 0; i < XUSER_MAX_COUNT; ++i) {
            if (!scan && i != xinput_id_) continue;
            XINPUT_STATE pad{};
            if (api.readState(i, &pad) != ERROR_SUCCESS) continue;
            xinput_id_ = i;
            joystick_id_ = -1;
            sample.has_joystick = true;
            const auto& g = pad.Gamepad;
            auto pedal = [](int v) {
                constexpr int threshold = XINPUT_GAMEPAD_TRIGGER_THRESHOLD;
                return 1000.f - 2000.f * std::max(v - threshold, 0) / (255 - threshold);
            };
            sample.axes = {std::clamp(g.sThumbLX * (1000.f / 32767.f), -1000.f, 1000.f),
                           pedal(g.bLeftTrigger), pedal(g.bRightTrigger)};
            sample.buttons = (g.wButtons & XINPUT_GAMEPAD_A ? 1u : 0u)
                           | (g.wButtons & XINPUT_GAMEPAD_B ? 2u : 0u)
                           | (g.wButtons & XINPUT_GAMEPAD_X ? 4u : 0u);
            return;
        }
        xinput_id_ = -1;
    }

    // WinMM exposes older USB wheels and joysticks. Missing Z must never apply throttle.
    if (joystick_id_ < 0 && !scan) return;
    const int count = joystick_id_ < 0 ? int(joyGetNumDevs()) : joystick_id_ + 1;
    for (int i = std::max(0, joystick_id_); i < count; ++i) {
        JOYINFOEX joy{};
        joy.dwSize = sizeof(joy);
        joy.dwFlags = JOY_RETURNX | JOY_RETURNY | JOY_RETURNZ | JOY_RETURNBUTTONS;
        JOYCAPSW caps{};
        if (joyGetPosEx(i, &joy) != JOYERR_NOERROR ||
            joyGetDevCapsW(i, &caps, sizeof(caps)) != JOYERR_NOERROR) continue;
        auto axis = [&](int slot, DWORD v, UINT lo, UINT hi) {
            if (hi <= lo) return;
            float x = std::clamp((float(v) - lo) * 2000.f / (hi - lo) - 1000.f, -1000.f, 1000.f);
            if (joystick_id_ != i) centered_axis_[slot] = slot != 0 && std::abs(x) < 150.f;
            // A spring-centred stick is at rest in the middle, unlike a separate pedal.
            if (centered_axis_[slot]) x = 1000.f + std::min(0.f, x + 100.f) * (2000.f / 900.f);
            sample.axes[slot] = x;
        };
        axis(0, joy.dwXpos, caps.wXmin, caps.wXmax);
        axis(1, joy.dwYpos, caps.wYmin, caps.wYmax);
        if (caps.wCaps & JOYCAPS_HASZ) axis(2, joy.dwZpos, caps.wZmin, caps.wZmax);
        sample.has_joystick = true;
        sample.buttons = joy.dwButtons;
        joystick_id_ = i;
        return;
    }
    joystick_id_ = -1;
#else
    (void)sample;
#endif
}

void InputDInput::poll(bool focused, bool free_fly) {
    if (scripted_) { state_ = test_input_; return; }
    if (!focused) { state_ = {}; return; }
    DeviceSample sample;
#ifdef _WIN32
    for (const auto& b : bindings_)
        if (b.source == Binding::Key) sample.keys[b.code] = (GetAsyncKeyState(b.code) & 0x8000) != 0;
    for (int key : {VK_LEFT, VK_RIGHT, VK_UP, VK_DOWN, VK_SPACE, VK_CONTROL})
        sample.keys[key] = (GetAsyncKeyState(key) & 0x8000) != 0;
    if (has_joy_bindings_) sampleJoystick(sample);
#endif
    applySample(sample, free_fly);
}

void InputDInput::applySample(const DeviceSample& sample, bool free_fly) {
    std::array<float, Count> values{};
    for (const auto& b : bindings_) {
        float v = 0.f;
        if (b.source == Binding::Key) v = sample.keys[b.code] ? 1.f : 0.f;
        else if (!sample.has_joystick) continue;
        else if (b.source == Binding::Button) v = (sample.buttons & (1u << b.code)) ? 1.f : 0.f;
        else v = std::clamp((sample.axes[b.code] - b.start) / (b.end - b.start), 0.f, 1.f);
        values[b.action] = std::max(values[b.action], v * b.scale);
    }
    std::array<bool, Count> pressed{};
    for (size_t i = 0; i < values.size(); ++i) {
        const bool down = values[i] > 0.5f;
        pressed[i] = down && !held_[i];
        held_[i] = down;
    }
    state_ = {};
    state_.toggle_camera = pressed[Camera];
    state_.save = pressed[Save];
    state_.load = pressed[Load];
    state_.toggle_recording = pressed[Movie];
    state_.toggle_wireframe = pressed[Wireframe];
    state_.toggle_lights = pressed[Lights];
    state_.signal_left = pressed[SignalLeft];
    state_.signal_right = pressed[SignalRight];
    state_.exit_game = pressed[Exit];

#ifdef _WIN32
    free_fly=free_fly || sample.keys[VK_MENU];
#endif
    if (!free_fly) {
        state_.steer_left = std::min(1.f, values[Left]);
        state_.steer_right = std::min(1.f, values[Right]);
        state_.throttle = std::min(1.f, values[Gas]);
        state_.brake = std::min(1.f, values[Brake]);
        state_.handbrake = std::min(1.f, values[Handbrake]);
        state_.shift_up = pressed[ShiftUp];
        state_.shift_down = pressed[ShiftDown];
        state_.reset_car = pressed[Reset];
        state_.toggle_duel = pressed[Duel];
        state_.road_start = pressed[RoadStart];
    }
#ifdef _WIN32
    // Camera navigation is independent from accelerator and steering.
    if (!free_fly && !sample.keys[VK_MENU]) return;
    float speed = held_[Run] ? 2.f : 1.f;
    if (held_[Faster]) speed *= std::clamp(values[Faster], 1.f, 16.f);
    if (held_[Slower]) speed /= std::clamp(values[Slower], 1.f, 16.f);
    state_.fly_fwd = speed * (values[Forward] - values[Backward]);
    state_.fly_right = speed * (values[StrafeRight] - values[StrafeLeft]);
    state_.fly_up = speed * (sample.keys[VK_SPACE] - sample.keys[VK_CONTROL]);
    state_.fly_yaw = float(sample.keys[VK_RIGHT] - sample.keys[VK_LEFT]);
    state_.fly_pitch = float(sample.keys[VK_UP] - sample.keys[VK_DOWN]);
#endif
}

} // namespace artyshock
