// Check all entry points used by the renderer without allocating a D3D device.
#include "engine/SceneShaders.hpp"
#include <windows.h>
#include <d3dcompiler.h>
#include <cstdio>
#include <cstring>

int main() {
    using namespace artyshock::shader;
    struct Entry { const char *source, *name, *profile; };
    const Entry shaders[] = {
        {vertex, "vsMain", "vs_3_0"}, {pixel, "psMain", "ps_3_0"},
        {pixel, "psShadow", "ps_3_0"}, {postPixel, "filterShadow", "ps_3_0"},
        {pixel, "psSky", "ps_3_0"}, {postVertex, "main", "vs_3_0"},
        {postPixel, "down", "ps_3_0"}, {postPixel, "blur", "ps_3_0"},
        {postPixel, "composite", "ps_3_0"}
    };
    bool ok = true;
    for (const auto& entry : shaders) {
        ID3DBlob* code = nullptr;
        ID3DBlob* messages = nullptr;
        HRESULT hr = D3DCompile(entry.source, std::strlen(entry.source), "SceneShaders",
                                nullptr, nullptr, entry.name, entry.profile,
                                D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, &code, &messages);
        if (messages) {
            std::fprintf(stderr, "%s: %s\n", entry.name, static_cast<const char*>(messages->GetBufferPointer()));
            messages->Release();
        }
        if (FAILED(hr) || !code || !code->GetBufferSize()) ok = false;
        if (code) code->Release();
    }
    return ok ? 0 : 1;
}
