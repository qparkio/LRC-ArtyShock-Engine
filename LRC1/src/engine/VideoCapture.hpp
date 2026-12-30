#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <vector>

namespace artyshock {

// A silent AVI stream. The caller supplies one tightly packed top-down BGRA
// image every 40 ms on the thread that started the recording.
class VideoCapture {
public:
    static constexpr unsigned fps = 25;
    static constexpr uint64_t maxBytes = 1024ull * 1024 * 1024;

    explicit VideoCapture(uint64_t byte_limit = maxBytes);
    ~VideoCapture();
    VideoCapture(const VideoCapture&) = delete;
    VideoCapture& operator=(const VideoCapture&) = delete;

    bool start(const std::filesystem::path& path, unsigned width, unsigned height);
    bool active() const { return session_ != nullptr; }
    void stop();
    // A false result finalizes the clip, including on reaching the size limit.
    bool append(const std::vector<uint8_t>& bgra);

private:
    struct Session;
    std::unique_ptr<Session> session_;
    uint64_t limit_;
};

} // namespace artyshock
