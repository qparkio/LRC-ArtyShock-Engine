#include "VideoCapture.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#include <vfw.h>
#include <wincodec.h>
#include <wrl/client.h>
#include <algorithm>

namespace artyshock {
using Microsoft::WRL::ComPtr;

namespace {
constexpr DWORD mjpg = mmioFOURCC('M', 'J', 'P', 'G');
// A single stream in classic AVI needs room for headers, stream alignment,
// each RIFF chunk, its optional pad byte and a 16-byte idx1 entry per frame.
constexpr uint64_t headerReserve = 64 * 1024;
constexpr uint64_t frameOverhead = 32;
}

struct VideoCapture::Session {
    PAVIFILE file = nullptr;
    PAVISTREAM stream = nullptr;
    ComPtr<IWICImagingFactory> factory;
    std::vector<uint8_t> bgr, jpeg;
    unsigned width, height, stride;
    LONG number = 0;
    uint64_t used = headerReserve;
    bool uninit_com = false;

    Session(unsigned w, unsigned h)
        : width(w), height(h), stride((w * 3u + 3u) & ~3u) {
        bgr.resize(size_t(stride) * height);
        jpeg.resize(bgr.size() + 65536);
        uninit_com = SUCCEEDED(CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED));
        AVIFileInit();
    }

    ~Session() {
        if (stream) AVIStreamRelease(stream);
        if (file) AVIFileRelease(file);
        factory.Reset();
        AVIFileExit();
        if (uninit_com) CoUninitialize();
    }

    // Encode individual keyframes with Windows Imaging Component. No codec
    // chooser, external process or third-party Video for Windows driver.
    DWORD encodeJpeg() {
        ComPtr<IWICStream> output;
        ComPtr<IWICBitmapEncoder> encoder;
        ComPtr<IWICBitmapFrameEncode> frame;
        WICPixelFormatGUID format = GUID_WICPixelFormat24bppBGR;
        ULARGE_INTEGER end{};
        if (FAILED(factory->CreateStream(&output)) ||
            FAILED(output->InitializeFromMemory(jpeg.data(), DWORD(jpeg.size()))) ||
            FAILED(factory->CreateEncoder(GUID_ContainerFormatJpeg, nullptr, &encoder)) ||
            FAILED(encoder->Initialize(output.Get(), WICBitmapEncoderNoCache)) ||
            FAILED(encoder->CreateNewFrame(&frame, nullptr)) ||
            FAILED(frame->Initialize(nullptr)) ||
            FAILED(frame->SetSize(width, height)) ||
            FAILED(frame->SetPixelFormat(&format)) || format != GUID_WICPixelFormat24bppBGR ||
            FAILED(frame->WritePixels(height, stride, UINT(bgr.size()), bgr.data())) ||
            FAILED(frame->Commit()) || FAILED(encoder->Commit()) ||
            FAILED(output->Seek(LARGE_INTEGER{}, STREAM_SEEK_CUR, &end)) ||
            end.QuadPart > jpeg.size()) return 0;
        return end.LowPart;
    }

    bool open(const std::filesystem::path& path) {
        // Test the encoder before fixing the stream format. When unavailable,
        // use an ordinary, bottom-up uncompressed Windows 24-bit bitmap.
        if (FAILED(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER,
                                    IID_IWICImagingFactory, reinterpret_cast<void**>(factory.GetAddressOf())))
            || !encodeJpeg()) factory.Reset();

        if (FAILED(AVIFileOpenW(&file, path.c_str(), OF_CREATE | OF_WRITE | OF_SHARE_DENY_WRITE, nullptr)))
            return false;
        AVISTREAMINFOW info{};
        info.fccType = streamtypeVIDEO;
        info.fccHandler = factory ? mjpg : mmioFOURCC('D', 'I', 'B', ' ');
        info.dwScale = 1;
        info.dwRate = VideoCapture::fps;
        info.dwSuggestedBufferSize = DWORD(bgr.size());
        info.dwQuality = DWORD(-1);
        info.rcFrame = {0, 0, LONG(width), LONG(height)};
        if (FAILED(AVIFileCreateStreamW(file, &stream, &info))) return false;

        BITMAPINFOHEADER fmt{};
        fmt.biSize = sizeof(fmt);
        fmt.biWidth = LONG(width);
        fmt.biHeight = LONG(height);
        fmt.biPlanes = 1;
        fmt.biBitCount = 24;
        fmt.biCompression = factory ? mjpg : BI_RGB;
        fmt.biSizeImage = DWORD(bgr.size());
        return SUCCEEDED(AVIStreamSetFormat(stream, 0, &fmt, sizeof(fmt)));
    }

    bool write(const std::vector<uint8_t>& bgra, uint64_t limit) {
        if (bgra.size() != size_t(width) * height * 4) return false;
        for (unsigned y = 0; y < height; ++y) {
            const auto* src = bgra.data() + size_t(y) * width * 4;
            auto* dst = bgr.data() + size_t(factory ? y : height - 1 - y) * stride;
            for (unsigned x = 0; x < width; ++x, src += 4, dst += 3) {
                dst[0] = src[0];
                dst[1] = src[1];
                dst[2] = src[2];
            }
        }
        const DWORD size = factory ? encodeJpeg() : DWORD(bgr.size());
        if (!size || used + size + frameOverhead > limit) return false;
        LONG frames = 0, bytes = 0;
        auto* data = factory ? jpeg.data() : bgr.data();
        if (FAILED(AVIStreamWrite(stream, number, 1, data, LONG(size), AVIIF_KEYFRAME,
                                  &frames, &bytes)) || frames != 1 || bytes != LONG(size)) return false;
        used += size + frameOverhead;
        ++number;
        return true;
    }
};

VideoCapture::VideoCapture(uint64_t byte_limit) : limit_(std::min(maxBytes, byte_limit)) {}
VideoCapture::~VideoCapture() = default;

bool VideoCapture::start(const std::filesystem::path& path, unsigned width, unsigned height) {
    if (active() || path.empty() || !width || !height || width > 8192 || height > 8192 ||
        limit_ <= headerReserve + frameOverhead) return false;
    std::error_code ec;
    if (std::filesystem::exists(path, ec) || ec) return false;
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path(), ec);
    if (ec) return false;
    auto session = std::make_unique<Session>(width, height);
    if (!session->open(path)) return false;
    session_ = std::move(session);
    return true;
}

bool VideoCapture::append(const std::vector<uint8_t>& bgra) {
    if (!session_) return false;
    if (session_->write(bgra, limit_)) return true;
    stop();
    return false;
}

void VideoCapture::stop() { session_.reset(); }

} // namespace artyshock
