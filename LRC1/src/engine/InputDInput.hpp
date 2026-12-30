#pragma once

#include "../core/ParamNode.hpp"
#include <array>
#include <cstdint>
#include <filesystem>
#include <vector>

namespace artyshock {

struct CarControlState {
    float steer_left = 0.0f;
    float steer_right = 0.0f;
    float throttle = 0.0f;
    float brake = 0.0f;
    float handbrake = 0.0f;
    bool shift_up = false;
    bool shift_down = false;
    bool toggle_camera = false;
    bool reset_car = false;
    bool toggle_duel = false;
    bool road_start = false;
    bool save = false;
    bool load = false;
    bool toggle_recording = false;
    bool toggle_wireframe = false;
    bool toggle_lights = false;
    bool signal_left = false;
    bool signal_right = false;
    bool exit_game = false;
    float fly_fwd = 0.0f;
    float fly_right = 0.0f;
    float fly_up = 0.0f;
    float fly_yaw = 0.0f;
    float fly_pitch = 0.0f;
};

// One input sample. PC_Joy uses signed axes in [-1000, 1000] and zero-based buttons.
struct DeviceSample {
    std::array<bool, 256> keys{};
    bool has_joystick = false;
    std::array<float, 3> axes{0.f, 1000.f, 1000.f};
    uint32_t buttons = 0;
};

class InputDInput {
public:
    InputDInput();
    bool loadSettings(const std::filesystem::path& settings_bin_path);
    void poll(bool window_focused, bool free_fly = false);
    void applySample(const DeviceSample& sample, bool free_fly = false);

    const std::vector<InputDeviceSection>& sections() const { return sections_; }
    const CarControlState& controlState() const { return state_; }
    int displayWidth() const { return width_; }
    int displayHeight() const { return height_; }
    float masterVolume() const { return volume_; }

    // Scripted simulation bypasses the desktop and controller even with no focused window.
    void setTestInput(const CarControlState& state) { test_input_ = state; scripted_ = true; }
    void clearTestInput() { scripted_ = false; state_ = {}; held_.fill(false); }

private:
    enum Action {
        Left, Right, Gas, Brake, Handbrake, ShiftUp, ShiftDown, Camera, Reset, Duel, RoadStart,
        Save, Load, Movie, Wireframe, Lights, SignalLeft, SignalRight, Exit,
        Forward, Backward, StrafeLeft, StrafeRight, Run, Faster, Slower, Count
    };
    struct Binding {
        enum Source { Key, Axis, Button };
        Action action;
        Source source;
        int code;
        float scale = 1.f;
        float start = 0.f;
        float end = 1000.f;
    };
    void configure();
    void sampleJoystick(DeviceSample& sample);

    std::vector<InputDeviceSection> sections_;
    std::vector<Binding> bindings_;
    std::array<bool, Count> held_{};
    CarControlState state_{}, test_input_{};
    bool scripted_ = false;
    int width_ = 1280, height_ = 720;
    float volume_ = 1.f;
    bool has_joy_bindings_ = false;
    int xinput_id_ = -1, joystick_id_ = -1;
    uint64_t next_scan_ms_ = 0;
    std::array<bool, 3> centered_axis_{};
};

} // namespace artyshock
