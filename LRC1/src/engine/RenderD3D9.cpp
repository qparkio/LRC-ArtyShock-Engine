#include "RenderD3D9.hpp"
#include "../car/BodyDamage.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <d3d9.h>
#include <d3dcompiler.h>
#include "SceneShaders.hpp"
#endif

namespace artyshock {
namespace {

uint32_t rd_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

int32_t rd_i32(const uint8_t* p) {
    return static_cast<int32_t>(rd_u32(p));
}

uint16_t rd_u16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) |
           static_cast<uint16_t>(static_cast<uint16_t>(p[1]) << 8);
}

float rd_f32(const uint8_t* p) {
    uint32_t u = rd_u32(p);
    float f = 0.0f;
    std::memcpy(&f, &u, 4);
    return f;
}

std::string normalize_stem(const std::string& path) {
    size_t slash = path.find_last_of("/\\");
    std::string base = (slash == std::string::npos) ? path : path.substr(slash + 1);
    for (char& c : base) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return base;
}

std::string buildPermSignature(const std::string& tech_name,
                               const std::unordered_map<std::string, std::string>& defines) {
    std::map<std::string, std::string> sorted(defines.begin(), defines.end());
    std::string sig = normalize_stem(tech_name);
    for (const auto& [k, v] : sorted) {
        sig += "|";
        sig += k;
        sig += "=";
        sig += v;
    }
    return sig;
}

bool extractD3D9ShaderBytecode(const uint8_t* blob, size_t len, size_t start_off,
                               std::vector<uint32_t>& out_dwords,
                               std::vector<ShaderConstDesc>& out_consts) {
    if (start_off < 4 || start_off + 8 > len) return false;
    uint32_t declared_bytes = rd_u32(blob + start_off - 4);
    if (declared_bytes < 8 || (declared_bytes % 4) != 0 || start_off + declared_bytes > len)
        return false;
    if (rd_u32(blob + start_off + declared_bytes - 4) != 0x0000FFFFu)
        return false;

    out_dwords.resize(declared_bytes / 4);
    for (size_t i = 0; i < out_dwords.size(); ++i) {
        out_dwords[i] = rd_u32(blob + start_off + i * 4);
    }

    size_t pos = start_off + 4;
    size_t end_pos = start_off + declared_bytes;
    while (pos + 4 <= end_pos) {
        uint32_t tok = rd_u32(blob + pos);
        if (tok == 0x0000FFFFu) break;
        uint32_t op = tok & 0xFFFFu;
        if (op == 0xFFFEu) {
            uint32_t clen = (tok >> 16) & 0x7FFFu;
            size_t cbytes = size_t(clen) * 4;
            if (pos + 4 + cbytes > end_pos) break;
            const uint8_t* cd = blob + pos + 4;
            if (cbytes >= 32 && std::memcmp(cd, "CTAB", 4) == 0) {
                const uint8_t* ctab = cd + 4;
                size_t ctab_len = cbytes - 4;
                uint32_t num_consts = rd_u32(ctab + 12);
                uint32_t const_off  = rd_u32(ctab + 16);
                if (const_off + size_t(num_consts) * 20 <= ctab_len) {
                    for (uint32_t ci = 0; ci < num_consts; ++ci) {
                        const uint8_t* ce = ctab + const_off + ci * 20;
                        uint32_t noff = rd_u32(ce + 0);
                        ShaderConstDesc desc;
                        desc.reg_set   = rd_u16(ce + 4);
                        desc.reg_index = rd_u16(ce + 6);
                        desc.reg_count = rd_u16(ce + 8);
                        if (noff < ctab_len) {
                            const char* s = reinterpret_cast<const char*>(ctab + noff);
                            size_t ml = ctab_len - noff, l = 0;
                            while (l < ml && s[l] != '\0') ++l;
                            desc.name.assign(s, l);
                        }
                        out_consts.push_back(std::move(desc));
                    }
                }
            }
            pos += 4 + cbytes;
        } else {
            uint32_t ilen = (tok >> 24) & 0x0Fu;
            pos += 4 + size_t(ilen) * 4;
        }
    }
    return true;
}

#ifdef _WIN32
D3DMATRIX viewFromAxesLH(const Vec3& eye, const Vec3& z, const Vec3& y) {
    // Preserve the basis from the camera controller. Subtracting two
    // world positions loses several bits at city coordinates.
    const Vec3 x{y.y*z.z-y.z*z.y, y.z*z.x-y.x*z.z, y.x*z.y-y.y*z.x};
    D3DMATRIX m{};
    m._11 = x.x; m._12 = y.x; m._13 = z.x; m._14 = 0.0f;
    m._21 = x.y; m._22 = y.y; m._23 = z.y; m._24 = 0.0f;
    m._31 = x.z; m._32 = y.z; m._33 = z.z; m._34 = 0.0f;
    m._41 = -(x.x * eye.x + x.y * eye.y + x.z * eye.z);
    m._42 = -(y.x * eye.x + y.y * eye.y + y.z * eye.z);
    m._43 = -(z.x * eye.x + z.y * eye.y + z.z * eye.z);
    m._44 = 1.0f;
    return m;
}

D3DMATRIX makePerspectiveFovLH(float fov_x_rad, float aspect, float zn, float zf) {
    // ArtyShock scales the angle itself with viewport height/width.
    float xs = 1.0f / std::tan(fov_x_rad * 0.5f);
    float ys = 1.0f / std::tan(fov_x_rad * 0.5f / std::max(aspect,0.5f));
    D3DMATRIX m{};
    m._11 = xs;
    m._22 = ys;
    m._33 = zf / (zf - zn);
    m._34 = 1.0f;
    m._43 = -zn * zf / (zf - zn);
    return m;
}

D3DMATRIX mulD3DMatrix(const D3DMATRIX& a, const D3DMATRIX& b) {
    D3DMATRIX r{};
    const float* ma = &a._11;
    const float* mb = &b._11;
    float* mr = &r._11;
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            mr[row * 4 + col] =
                ma[row * 4 + 0] * mb[0 * 4 + col] +
                ma[row * 4 + 1] * mb[1 * 4 + col] +
                ma[row * 4 + 2] * mb[2 * 4 + col] +
                ma[row * 4 + 3] * mb[3 * 4 + col];
        }
    }
    return r;
}

struct SkidVertex {
    float x, y, z;
    DWORD color;
    float u, v;
};
constexpr DWORD SKID_D3D_FVF = D3DFVF_XYZ | D3DFVF_DIFFUSE | D3DFVF_TEX1;

struct HudVertex {
    float x, y, z, rhw;
    DWORD color;
    float u, v;
};
constexpr DWORD HUD_D3D_FVF = D3DFVF_XYZRHW | D3DFVF_DIFFUSE | D3DFVF_TEX1;

struct PostQuadUV {
    float u, v;
};
#endif

} // namespace

ResImage::~ResImage() {
#ifdef _WIN32
    if (d3d_tex) { d3d_tex->Release(); d3d_tex = nullptr; }
    if (d3d_cube) { d3d_cube->Release(); d3d_cube = nullptr; }
#endif
}

ResTech::~ResTech() {
#ifdef _WIN32
    if (vs) { vs->Release(); vs = nullptr; }
    if (ps) { ps->Release(); ps = nullptr; }
#endif
}

GpuMesh::~GpuMesh() {
#ifdef _WIN32
    if (vb) { vb->Release(); vb = nullptr; }
    if (ib) { ib->Release(); ib = nullptr; }
#endif
}

RenderD3D9::~RenderD3D9() {
    shutdown();
}

bool ArtTexHeader::parse(const std::vector<uint8_t>& bytes, ArtTexHeader& out) {
    if (bytes.size() < 32 || std::memcmp(bytes.data(), "2.11", 4) != 0) return false;
    std::memcpy(out.magic, bytes.data(), 4);
    out.flags      = rd_u32(bytes.data() + 4);
    out.is_cube    = rd_u32(bytes.data() + 8);
    out.width      = rd_u32(bytes.data() + 12);
    out.height     = rd_u32(bytes.data() + 16);
    out.format     = static_cast<ArtTexFormat>(rd_u32(bytes.data() + 20));
    out.mip_count  = rd_u32(bytes.data() + 24);
    out.face_count = rd_u32(bytes.data() + 28);
    return true;
}

bool ResFont::load(const std::vector<uint8_t>& bytes) {
    // Header, nul-terminated face name, then 45 bytes per glyph.
    const auto* p=bytes.data();
    if(bytes.size()<41 || rd_u32(p)!=1 || rd_u32(p+20)!=1)return false;
    const auto nameLength=rd_u32(p+4), count=rd_u32(p+12);
    if(!nameLength || nameLength>bytes.size()-40 || p[39+nameLength]!=0 ||
       !count || count>256 || bytes.size()!=40+size_t(nameLength)+45*count)return false;
    float design=rd_f32(p+16),w=float(rd_u32(p+28)),h=float(rd_u32(p+32));
    if(!(design>0 && design<=256 && w>0 && w<=8192 && h>0 && h<=8192))return false;
    std::array<Glyph,256> table{};
    p+=40+nameLength;
    for(uint32_t i=0;i<count;++i,p+=45) {
        auto ch=rd_u32(p);
        if(ch>=table.size() || p[28]!=0 || table[ch].x1!=0)return false;
        Glyph g{rd_f32(p+4),rd_f32(p+8),rd_f32(p+12),rd_f32(p+29),rd_f32(p+33),
                rd_f32(p+37),rd_f32(p+41)};
        if(!(g.x0>=-.5f && g.x1>g.x0 && g.x1<=w+.5f && g.y0>=-.5f &&
             g.y1>g.y0 && g.y1<=h+.5f && g.width>=0 && g.width<=w &&
             std::abs(g.left)<=w && std::abs(g.right)<=w))return false;
        table[ch]=g;
    }
    glyphs=table;
    size=design;
    width=w;
    height=h;
    return true;
}

void RenderD3D9::registerFont(const LoadedResource& res) {
    if(normalize_stem(res.name)!="sysfont")return;
    Ptr<ResFont> font(new ResFont());
    if(font->load(res.payload)) font_=std::move(font);
}

bool RenderD3D9::loadTechBin(const std::vector<uint8_t>& tech_bin_bytes) {
    tech_bin_states_.clear();
    if (tech_bin_bytes.size() < 4) return false;
    const uint8_t* b = tech_bin_bytes.data();
    size_t len = tech_bin_bytes.size();
    size_t pos = 0;

    uint32_t cnt = rd_u32(b + pos); pos += 4;
    if (cnt > 8192) return false;
    tech_bin_states_.reserve(cnt);

    for (uint32_t i = 0; i < cnt; ++i) {
        if (pos + 8 > len) break;
        TechBinStateCmd st;
        st.cmd      = rd_u32(b + pos);
        st.state_id = rd_i32(b + pos + 4);
        pos += 8;

        if (st.cmd == 1) { // SamplerState
            if (pos + 12 > len) return false;
            st.arg0 = rd_u32(b + pos);
            st.arg1 = rd_u32(b + pos + 4);
            st.arg2 = rd_u32(b + pos + 8);
            pos += 12;
        } else if (st.cmd == 2) { // SetTexture
            if (pos + 4 > len) return false;
            st.arg0 = rd_u32(b + pos);
            pos += 4;
        } else if (st.cmd == 3 || st.cmd == 4) { // VSNull / PSNull
            // state_id only
        } else if (st.cmd == 5) { // RenderState
            if (pos + 8 > len) return false;
            st.arg0 = rd_u32(b + pos);
            st.arg1 = rd_u32(b + pos + 4);
            pos += 8;
        } else if (st.cmd == 6) { // TextureStageState
            if (pos + 12 > len) return false;
            st.arg0 = rd_u32(b + pos);
            st.arg1 = rd_u32(b + pos + 4);
            st.arg2 = rd_u32(b + pos + 8);
            pos += 12;
        } else if (st.cmd == 7) { // VertexDeclaration + 8 stream strides
            if (pos + 4 > len) return false;
            uint32_t ne = rd_u32(b + pos);
            st.arg0 = ne;
            size_t skip = 4 + size_t(ne) * 8 + 32;
            if (pos + skip > len) return false;
            pos += skip;
        } else if (st.cmd == 8 || st.cmd == 10) { // VertexShader / PixelShader
            if (pos + 4 > len) return false;
            uint32_t bl = rd_u32(b + pos);
            st.arg0 = bl;
            if (pos + 4 + bl > len) return false;
            pos += 4 + bl;
        } else if (st.cmd == 9) { // VSConstantF
            if (pos + 12 > len) return false;
            st.arg0 = rd_u32(b + pos);
            st.arg1 = rd_u32(b + pos + 4);
            uint32_t vc = rd_u32(b + pos + 8);
            st.arg2 = vc;
            pos += 12;
            if (pos + size_t(vc) * 16 > len) return false;
            st.float_data.resize(size_t(vc) * 4);
            for (size_t f = 0; f < st.float_data.size(); ++f) st.float_data[f] = rd_f32(b + pos + f * 4);
            pos += size_t(vc) * 16;
        } else if (st.cmd == 11) { // PSConstantF
            if (pos + 8 > len) return false;
            st.arg0 = rd_u32(b + pos);
            uint32_t vc = rd_u32(b + pos + 4);
            st.arg2 = vc;
            pos += 8;
            if (pos + size_t(vc) * 16 > len) return false;
            st.float_data.resize(size_t(vc) * 4);
            for (size_t f = 0; f < st.float_data.size(); ++f) st.float_data[f] = rd_f32(b + pos + f * 4);
            pos += size_t(vc) * 16;
        } else {
            break;
        }
        tech_bin_states_.push_back(std::move(st));
    }
    return !tech_bin_states_.empty();
}

bool RenderD3D9::initialize(void* hwnd, uint32_t width, uint32_t height, bool fullscreen, bool indoor) {
    indoor_=indoor;
    exposure_.reset(indoor_);
    fps_elapsed_=0;
    fps_counter_=draw_errors_=water_age_=0;
    fps_=1;
    lights_=wireframe_=brake_=reverse_=false;
    turn_lamp_=0;
    signal_=0;
    hwnd_ = hwnd;
    width_ = width ? width : 1280;
    height_ = height ? height : 720;
    fullscreen_ = fullscreen;

#ifdef _WIN32
    if (!hwnd_) return true;
    RECT rc{};
    if (GetClientRect(static_cast<HWND>(hwnd), &rc) && rc.right>0 && rc.bottom>0) {
        width_ = rc.right;
        height_ = rc.bottom;
    }

    d3d9_ = Direct3DCreate9(D3D_SDK_VERSION);
    if (!d3d9_) return false;

    D3DPRESENT_PARAMETERS pp{};
    pp.BackBufferWidth = width_;
    pp.BackBufferHeight = height_;
    pp.BackBufferFormat = fullscreen_ ? D3DFMT_X8R8G8B8 : D3DFMT_UNKNOWN;
    pp.BackBufferCount = 1;
    pp.SwapEffect = D3DSWAPEFFECT_DISCARD;
    pp.hDeviceWindow = static_cast<HWND>(hwnd_);
    pp.Windowed = fullscreen_ ? FALSE : TRUE;
    pp.EnableAutoDepthStencil = TRUE;
    pp.AutoDepthStencilFormat = D3DFMT_D24S8;
    pp.PresentationInterval = D3DPRESENT_INTERVAL_ONE;

    const D3DFORMAT depth_fmts[] = {D3DFMT_D24S8, D3DFMT_D24X8, D3DFMT_D16};
    const DWORD intervals[] = {D3DPRESENT_INTERVAL_ONE, D3DPRESENT_INTERVAL_IMMEDIATE};
    const DWORD vp_flags[] = {D3DCREATE_HARDWARE_VERTEXPROCESSING, D3DCREATE_SOFTWARE_VERTEXPROCESSING};

    HRESULT hr = E_FAIL;
    for (DWORD iv : intervals) {
        for (D3DFORMAT df : depth_fmts) {
            for (DWORD vf : vp_flags) {
                D3DPRESENT_PARAMETERS try_pp = pp;
                try_pp.AutoDepthStencilFormat = df;
                try_pp.PresentationInterval = iv;
                hr = d3d9_->CreateDevice(
                    D3DADAPTER_DEFAULT, D3DDEVTYPE_HAL, static_cast<HWND>(hwnd_),
                    vf, &try_pp, &device_);
                if (SUCCEEDED(hr) && device_) break;
            }
            if (SUCCEEDED(hr) && device_) break;
        }
        if (SUCCEEDED(hr) && device_) break;
    }
    if (FAILED(hr) || !device_) {
        std::fprintf(stderr, "[RenderD3D9] CreateDevice failed (hr=0x%08lX, adapters=%u)\n",
                     static_cast<unsigned long>(hr), d3d9_->GetAdapterCount());
        return false;
    }

    auto makeSolid2x2 = [&](uint32_t argb, IDirect3DTexture9** out_tex) {
        if (SUCCEEDED(device_->CreateTexture(2, 2, 1, 0, D3DFMT_A8R8G8B8, D3DPOOL_MANAGED, out_tex, nullptr))) {
            D3DLOCKED_RECT lr{};
            if (SUCCEEDED((*out_tex)->LockRect(0, &lr, nullptr, 0))) {
                for (int y = 0; y < 2; ++y) {
                    uint32_t* row = reinterpret_cast<uint32_t*>(static_cast<uint8_t*>(lr.pBits) + y * lr.Pitch);
                    row[0] = argb; row[1] = argb;
                }
                (*out_tex)->UnlockRect(0);
            }
        }
    };
    makeSolid2x2(0xFFFFFFFFu, &white_fallback_tex_);
    makeSolid2x2(0xFF808080u, &neutral_detail_tex_); // 0.5 neutral signed detail map (2*(0.5-0.5)=0)
    initSmokeTexture();

    // Unified 80-byte vertex declaration supporting ALL generalMtl_0..34, water_7..10, and skyBox_0..3 SM2.0 shaders!
    static const D3DVERTEXELEMENT9 geo_elems[] = {
        {0,  0, D3DDECLTYPE_FLOAT3, D3DDECLMETHOD_DEFAULT, D3DDECLUSAGE_POSITION, 0},
        {0, 12, D3DDECLTYPE_FLOAT3, D3DDECLMETHOD_DEFAULT, D3DDECLUSAGE_NORMAL,   0},
        {0, 24, D3DDECLTYPE_FLOAT4, D3DDECLMETHOD_DEFAULT, D3DDECLUSAGE_COLOR,    0},
        {0, 40, D3DDECLTYPE_FLOAT4, D3DDECLMETHOD_DEFAULT, D3DDECLUSAGE_TANGENT,  0},
        {0, 56, D3DDECLTYPE_FLOAT2, D3DDECLMETHOD_DEFAULT, D3DDECLUSAGE_TEXCOORD, 0},
        {0, 64, D3DDECLTYPE_FLOAT2, D3DDECLMETHOD_DEFAULT, D3DDECLUSAGE_TEXCOORD, 1},
        {0, 72, D3DDECLTYPE_FLOAT2, D3DDECLMETHOD_DEFAULT, D3DDECLUSAGE_TEXCOORD, 2},
        D3DDECL_END()
    };
    device_->CreateVertexDeclaration(geo_elems, &geo_vdecl_);

    // Post-process fullscreen quad VDecl matching avgExpose_6 & glow* shaders: (0,0,FLOAT2,0,TEXCOORD,0)
    static const D3DVERTEXELEMENT9 post_elems[] = {
        {0, 0, D3DDECLTYPE_FLOAT2, D3DDECLMETHOD_DEFAULT, D3DDECLUSAGE_TEXCOORD, 0},
        D3DDECL_END()
    };
    device_->CreateVertexDeclaration(post_elems, &post_vdecl_);

    if (!geo_vdecl_ || !post_vdecl_ || !initShaders()) return false;
    initPostProcessTargets();

    device_->SetRenderState(D3DRS_ZENABLE, TRUE);
    device_->SetRenderState(D3DRS_CULLMODE, D3DCULL_NONE);
    device_->SetRenderState(D3DRS_LIGHTING, TRUE);
    device_->SetRenderState(D3DRS_NORMALIZENORMALS, TRUE);

    setSceneLighting(ambient_hdr_, direct_hdr_, sun_dir_);

    D3DMATERIAL9 mat{};
    mat.Diffuse = {1.0f, 1.0f, 1.0f, 1.0f};
    mat.Ambient = {1.0f, 1.0f, 1.0f, 1.0f};
    mat.Specular = {0.4f, 0.4f, 0.4f, 1.0f};
    mat.Power = 24.0f;
    device_->SetMaterial(&mat);

    D3DCAPS9 caps{};
    device_->GetDeviceCaps(&caps);
    for (DWORD stage = 0; stage < 8; ++stage) {
        // Both startup/tech.bin files select linear sampling of each mip, and
        // linear interpolation between mips. MaxAnisotropy is dormant in this mode.
        device_->SetSamplerState(stage,D3DSAMP_MINFILTER,D3DTEXF_LINEAR);
        device_->SetSamplerState(stage,D3DSAMP_MAXANISOTROPY,std::min<DWORD>(4,caps.MaxAnisotropy));
        device_->SetSamplerState(stage,D3DSAMP_MIPMAPLODBIAS,0);
        device_->SetSamplerState(stage,D3DSAMP_MAXMIPLEVEL,0);
        device_->SetSamplerState(stage,D3DSAMP_SRGBTEXTURE,FALSE);
        device_->SetSamplerState(stage,D3DSAMP_ADDRESSW,D3DTADDRESS_WRAP);
        device_->SetSamplerState(stage, D3DSAMP_MAGFILTER, D3DTEXF_LINEAR);
        device_->SetSamplerState(stage, D3DSAMP_MIPFILTER, D3DTEXF_LINEAR);
        device_->SetSamplerState(stage, D3DSAMP_ADDRESSU, D3DTADDRESS_WRAP);
        device_->SetSamplerState(stage, D3DSAMP_ADDRESSV, D3DTADDRESS_WRAP);
    }
#endif
    return true;
}

void RenderD3D9::initSmokeTexture() {
#ifdef _WIN32
    if (!device_) return;
    constexpr uint32_t SZ = 64;
    if (FAILED(device_->CreateTexture(SZ, SZ, 1, 0, D3DFMT_A8R8G8B8, D3DPOOL_MANAGED, &smoke_tex_, nullptr)) || !smoke_tex_)
        return;
    D3DLOCKED_RECT lr{};
    if (SUCCEEDED(smoke_tex_->LockRect(0, &lr, nullptr, 0))) {
        for (uint32_t y = 0; y < SZ; ++y) {
            uint32_t* row = reinterpret_cast<uint32_t*>(static_cast<uint8_t*>(lr.pBits) + y * lr.Pitch);
            float fy = (static_cast<float>(y) + 0.5f) / (SZ * 0.5f) - 1.0f;
            for (uint32_t x = 0; x < SZ; ++x) {
                float fx = (static_cast<float>(x) + 0.5f) / (SZ * 0.5f) - 1.0f;
                float r2 = fx * fx + fy * fy;
                // Soft billowing radial puff with subtle multi-frequency wisps
                float wisp = 0.85f + 0.15f * std::sin(fx * 7.0f + fy * 5.0f) * std::cos(fy * 6.0f - fx * 4.0f);
                float falloff = std::max(0.0f, 1.0f - r2);
                float alpha = falloff * falloff * wisp;
                uint8_t a = static_cast<uint8_t>(std::clamp(alpha * 225.0f, 0.0f, 225.0f));
                uint8_t lum = static_cast<uint8_t>(215 + 32 * falloff);
                row[x] = D3DCOLOR_ARGB(a, lum, lum, std::min<uint8_t>(255, lum + 5));
            }
        }
        smoke_tex_->UnlockRect(0);
    }
#endif
}

void RenderD3D9::initPostProcessTargets() {
#ifdef _WIN32
    if (!device_) return;
    device_->GetRenderTarget(0, &backbuffer_surf_);

    if (FAILED(device_->CreateTexture(width_, height_, 1, D3DUSAGE_RENDERTARGET,
                                      D3DFMT_A8R8G8B8, D3DPOOL_DEFAULT, &rt_scene_, nullptr))) {
        releasePostProcessTargets();
        return;
    }

    uint32_t gw = std::max(4u, width_ / 4u);
    uint32_t gh = std::max(4u, height_ / 4u);
    for (int i = 0; i < GLOW_LEVELS; ++i) {
        glow_w_[i] = gw;
        glow_h_[i] = gh;
        const auto fmt=indoor_ ? D3DFMT_A2B10G10R10 : D3DFMT_A8R8G8B8;
        if (FAILED(device_->CreateTexture(gw, gh, 1, D3DUSAGE_RENDERTARGET,
                                          fmt, D3DPOOL_DEFAULT, &rt_glow_[i], nullptr)) ||
            FAILED(device_->CreateTexture(gw, gh, 1, D3DUSAGE_RENDERTARGET,
                                          fmt, D3DPOOL_DEFAULT, &rt_glow_tmp_[i], nullptr))) {
            releasePostProcessTargets();
            return;
        }
        gw = std::max(2u, (gw+1) / 2u);
        gh = std::max(2u, (gh+1) / 2u);
        if (indoor_ && i==0) {gw=128;gh=96;}
    }

    // Frunze meters a 64-square world pass. MEGA meters the already
    // exposed scene (including vehicles), starting at quarter resolution.
    const D3DFORMAT meterFormat=indoor_ ? D3DFMT_G16R16F : D3DFMT_G32R32F;
    auto meter=[&](UINT w,UINT h,IDirect3DTexture9** tex) {
        return SUCCEEDED(device_->CreateTexture(w,h,1,D3DUSAGE_RENDERTARGET,
                                    meterFormat,D3DPOOL_DEFAULT,tex,nullptr));
    };
    if ((indoor_ && !meter(glow_w_[0],glow_h_[0],&rt_meter_)) ||
        !meter(64,64,&rt_expose_64_) || !meter(16,16,&rt_expose_16_) ||
        !meter(4,4,&rt_expose_4_) || !meter(1,1,&rt_expose_1_) ||
        FAILED(device_->CreateOffscreenPlainSurface(1,1,meterFormat,
                                      D3DPOOL_SYSTEMMEM,&sysmem_expose_1_,nullptr))) ++draw_errors_;
#endif
}

void RenderD3D9::releasePostProcessTargets() {
#ifdef _WIN32
    auto relTex = [](IDirect3DTexture9*& t) { if (t) { t->Release(); t = nullptr; } };
    relTex(rt_scene_);
    for (int i = 0; i < GLOW_LEVELS; ++i) {
        relTex(rt_glow_[i]);
        relTex(rt_glow_tmp_[i]);
    }
    relTex(rt_meter_);
    relTex(rt_expose_1_);
    relTex(rt_expose_64_);
    relTex(rt_expose_16_);
    relTex(rt_expose_4_);
    if (sysmem_expose_1_) { sysmem_expose_1_->Release(); sysmem_expose_1_ = nullptr; }
    if (backbuffer_surf_) { backbuffer_surf_->Release(); backbuffer_surf_ = nullptr; }
    scene_in_offscreen_rt_ = false;
#endif
}

void RenderD3D9::shutdown() {
    world_instances_.clear();
    point_lights_.clear();
    active_lights_={};
    reflection_face_=0;
    sky_mesh_ = Ptr<GpuMesh>{};
    water_mesh_ = Ptr<GpuMesh>{};
    skybox_tech_ = Ptr<ResTech>{};
    water_tech_ = Ptr<ResTech>{};
    tech_avg_expose_ = Ptr<ResTech>{};
    tech_glow_avg4x4_ = Ptr<ResTech>{};
    tech_glow_avg2x2_ = Ptr<ResTech>{};
    tech_glow_blur_ = Ptr<ResTech>{};
    tech_glow_scr_ = Ptr<ResTech>{};
    clearSkidMarks();

    releasePostProcessTargets();

    cube_by_stem_.clear();
    tex_by_stem_.clear();
    img_by_stem_.clear();
    textures_.clear();
    font_=nullptr;
    fps_elapsed_=0;
    fps_=1;
    fps_counter_=0;
    unique_perms_.clear();
    techniques_.clear();
    tech_bin_states_.clear();
    compiled_shader_programs_ = 0;

#ifdef _WIN32
    for (auto** ps : {&scene_ps_, &sky_ps_, &down_ps_, &blur_ps_, &finish_ps_}) {
        if (*ps) { (*ps)->Release(); *ps=nullptr; }
    }
    for (auto** vs : {&scene_vs_, &quad_vs_}) {
        if (*vs) { (*vs)->Release(); *vs=nullptr; }
    }
    if (shadow_restore_) { shadow_restore_->Release(); shadow_restore_=nullptr; }
    if (shadow_mask_) { shadow_mask_->Release(); shadow_mask_=nullptr; }
    if (shadow_ps_) { shadow_ps_->Release(); shadow_ps_=nullptr; }
    if (shadow_temp_) { shadow_temp_->Release(); shadow_temp_=nullptr; }
    if (shadow_depth_) { shadow_depth_->Release(); shadow_depth_=nullptr; }
    if (saved_depth_) { saved_depth_->Release(); saved_depth_=nullptr; }
    if (shadow_filter_) { shadow_filter_->Release(); shadow_filter_=nullptr; }
    shadow_ready_=false;
    if (reflection_) { reflection_->Release(); reflection_=nullptr; }
    if (water_reflection_) {water_reflection_->Release();water_reflection_=nullptr;}
    water_age_=0;
    have_cube_ = false;
    if (readback_) { readback_->Release(); readback_=nullptr; }
    for (auto* tex:wave_frames_) tex->Release();
    wave_frames_.clear();
    if (post_vdecl_) { post_vdecl_->Release(); post_vdecl_ = nullptr; }
    if (geo_vdecl_) { geo_vdecl_->Release(); geo_vdecl_ = nullptr; }
    if (smoke_tex_) { smoke_tex_->Release(); smoke_tex_ = nullptr; }
    if (neutral_detail_tex_) { neutral_detail_tex_->Release(); neutral_detail_tex_ = nullptr; }
    if (white_fallback_tex_) { white_fallback_tex_->Release(); white_fallback_tex_ = nullptr; }
    if (device_) { device_->Release(); device_ = nullptr; }
    if (d3d9_) { d3d9_->Release(); d3d9_ = nullptr; }
#endif
}

void RenderD3D9::setCameraAxes(const Vec3& eye, const Vec3& forward, const Vec3& up, float fov_x_rad,
                       float z_near, float z_far) {
    cam_eye_ = eye;
    cam_forward_ = forward;
    cam_up_ = up;
    cam_fov_x_rad_ = fov_x_rad;
    cam_near_=z_near;
    cam_far_=z_far;
}

void RenderD3D9::setSceneLighting(const Vec3& ambient_hdr, const Vec3& direct_hdr, const Vec3& sun_dir) {
    ambient_hdr_ = ambient_hdr;
    direct_hdr_ = direct_hdr;
    float slen = std::sqrt(sun_dir.x * sun_dir.x + sun_dir.y * sun_dir.y + sun_dir.z * sun_dir.z);
    if (slen > 1e-4f) {
        sun_dir_ = {sun_dir.x / slen, sun_dir.y / slen, sun_dir.z / slen};
    }

#ifdef _WIN32
    if (!device_) return;
    auto tone = [&](float v) { return std::clamp(v * exposure_.cones * 1.15f, 0.15f, 1.0f); };
    float ar = std::clamp(ambient_hdr_.x / 320.0f, 0.30f, 0.65f);
    float ag = std::clamp(ambient_hdr_.y / 320.0f, 0.32f, 0.68f);
    float ab = std::clamp(ambient_hdr_.z / 320.0f, 0.36f, 0.75f);

    device_->SetRenderState(D3DRS_AMBIENT, D3DCOLOR_COLORVALUE(ar, ag, ab, 1.0f));

    D3DLIGHT9 sun{};
    sun.Type = D3DLIGHT_DIRECTIONAL;
    sun.Diffuse = {tone(direct_hdr_.x), tone(direct_hdr_.y), tone(direct_hdr_.z), 1.0f};
    sun.Ambient = {ar * 0.65f, ag * 0.65f, ab * 0.65f, 1.0f};
    sun.Specular = {0.45f, 0.44f, 0.40f, 1.0f};
    sun.Direction = {sun_dir_.x, sun_dir_.y, sun_dir_.z};
    device_->SetLight(0, &sun);
    device_->LightEnable(0, TRUE);
#endif
}

void RenderD3D9::setSkyMesh(const Ptr<GpuMesh>& sky_mesh, float scale) {
    sky_mesh_ = sky_mesh;
    sky_scale_ = scale;
}

void RenderD3D9::setWaterMesh(const Ptr<GpuMesh>& water_mesh, const Mat4& water_mat) {
    water_mesh_ = water_mesh;
    water_mat_ = water_mat;
}

void RenderD3D9::clearWorldInstances() {
    world_instances_.clear();
}

void RenderD3D9::addWorldInstance(const Ptr<GpuMesh>& mesh, const Mat4& world_mat, bool is_identity) {
    if (!mesh) return;
    world_instances_.push_back(WorldMeshInstance{mesh, world_mat, is_identity});
}

void RenderD3D9::addSkidSegment(int wheel,const SkidQuad& q) {
    auto& track=traces_.at(wheel);
    // Each wheel has its own vertex budget. Once full, keep the last
    // portion in a second buffer and fade it while the next run is drawn.
    constexpr size_t capacity=1875*3/4, tail=625*3/4;
    if (track.segments.size()>=capacity) {
        track.fading.assign(track.segments.end()-tail,track.segments.end());
        track.segments.clear();
    }
    track.segments.push_back(q);
}

void RenderD3D9::ageSkidMarks() {
    for(auto& track:traces_) {
        bool any=false;
        for(auto& q:track.fading) {
            q.alpha=std::max(0.f,q.alpha-1.f/255.f);
            q.previous_alpha=std::max(0.f,q.previous_alpha-1.f/255.f);
            any|=q.alpha>0 || q.previous_alpha>0;
        }
        if(!any)track.fading.clear();
    }
}

bool RenderD3D9::beginFrame(float elapsed_sec, float dt, bool startup) {
    frame_time_sec_ = elapsed_sec;
    fps_elapsed_+=dt;
    ++fps_counter_;
    if (fps_elapsed_>1.f) {
        fps_=fps_counter_;
        fps_counter_=0;
        fps_elapsed_=0;
    }
    post_resolved_this_frame_ = false;

#ifdef _WIN32
    if (!device_) return true;

    // Render 3D HDR scene into offscreen rt_scene_ whenever 5-octave Glow pipeline is ready!
    scene_in_offscreen_rt_ = false;
    static_draws_=moving_draws_=0;
    shadow_ready_=false;
    device_->SetRenderState(D3DRS_FILLMODE,wireframe_?D3DFILL_WIREFRAME:D3DFILL_SOLID);
    for (DWORD k=0;k<6;k++) {
        device_->SetSamplerState(k,D3DSAMP_MINFILTER,D3DTEXF_LINEAR);
        device_->SetSamplerState(k,D3DSAMP_MAGFILTER,D3DTEXF_LINEAR);
        device_->SetSamplerState(k,D3DSAMP_MIPFILTER,D3DTEXF_LINEAR);
        device_->SetSamplerState(k,D3DSAMP_ADDRESSU,D3DTADDRESS_WRAP);
        device_->SetSamplerState(k,D3DSAMP_ADDRESSV,D3DTADDRESS_WRAP);
    }
    if (rt_scene_ && backbuffer_surf_ && finish_ps_) {
        IDirect3DSurface9* scene_surf = nullptr;
        if (SUCCEEDED(rt_scene_->GetSurfaceLevel(0, &scene_surf)) && scene_surf) {
            if (SUCCEEDED(device_->SetRenderTarget(0, scene_surf))) {
                scene_in_offscreen_rt_ = true;
            }
            scene_surf->Release();
        }
    }

    const auto horizon=D3DCOLOR_ARGB(0,32,64,128);
    // The outdoor colour pass shares the cleared depth buffer, but
    // switches to a persistent target. Cutouts write RGB only. Their
    // glow therefore depends on the overflow left by earlier frames.
    const bool retain=scene_in_offscreen_rt_ && !indoor_ && !startup && !wireframe_;
    device_->Clear(0,nullptr,D3DCLEAR_ZBUFFER|(retain?0:D3DCLEAR_TARGET),horizon,1.0f,0);
    if (FAILED(device_->BeginScene())) return false;
    if (!indoor_ && !wireframe_) measureScene(dt,false);
    // The first indoor meter sees the clear colour from outside
    // the map. The next one sees the unlit car during a context change.
    lamps_loaded_=indoor_ && !startup;
    active_lights_={};
    if (!wireframe_ && !startup) {
        if(water_mesh_) refreshWaterReflection();
        refreshReflection();
    }

    D3DMATRIX view = viewFromAxesLH(cam_eye_, cam_forward_, cam_up_);
    float aspect = static_cast<float>(width_) / static_cast<float>(std::max(1u, height_));
    D3DMATRIX proj = makePerspectiveFovLH(cam_fov_x_rad_, aspect, cam_near_, cam_far_);
    device_->SetTransform(D3DTS_VIEW, &view);
    device_->SetTransform(D3DTS_PROJECTION, &proj);
#endif
    return true;
}

bool RenderD3D9::initShaders() {
    auto compile = [&](const char* text, const char* entry, bool vertex, auto make) {
        ID3DBlob* code = nullptr; ID3DBlob* errors = nullptr;
        HRESULT hr = D3DCompile(text, std::strlen(text), "ArtyShock", nullptr, nullptr, entry,
            vertex ? "vs_3_0" : "ps_3_0", D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, &code, &errors);
        if (errors) {
            std::fprintf(stderr,"%s: %s\n",entry,(const char*)errors->GetBufferPointer());
            errors->Release();
        }
        if (FAILED(hr) || !code) return false;
        hr = make(static_cast<const DWORD*>(code->GetBufferPointer()));
        code->Release();
        return SUCCEEDED(hr);
    };
    auto vs = [&](const char* src,const char* entry,IDirect3DVertexShader9** out) {
        return compile(src,entry,true,[&](const DWORD* b){return device_->CreateVertexShader(b,out);});
    };
    auto ps = [&](const char* src,const char* entry,IDirect3DPixelShader9** out) {
        return compile(src,entry,false,[&](const DWORD* b){return device_->CreatePixelShader(b,out);});
    };
    return ps(shader::postPixel,"filterShadow",&shadow_filter_) &&
           ps(shader::pixel,"psShadow",&shadow_ps_) && vs(shader::vertex,"vsMain",&scene_vs_) && ps(shader::pixel,"psMain",&scene_ps_) &&
           ps(shader::pixel,"psSky",&sky_ps_) && vs(shader::postVertex,"main",&quad_vs_) &&
           ps(shader::postPixel,"down",&down_ps_) && ps(shader::postPixel,"blur",&blur_ps_) &&
           ps(shader::postPixel,"composite",&finish_ps_);
}

// Fit a 512-square perspective projector to the moving hierarchy. The
// three filter steps use two independent targets to avoid read/write aliasing.
bool RenderD3D9::beginCarShadow(const Vec3& center,float radius) {
    shadow_ready_=false;
    if(!device_ || wireframe_ || radius<=0.f || !findD3DCubeTexture("envmap_rgb")) return false;
    constexpr UINT size=512;
    for(auto** map:{&shadow_mask_,&shadow_temp_}) {
        if(!*map && FAILED(device_->CreateTexture(size,size,1,D3DUSAGE_RENDERTARGET,
                D3DFMT_A8R8G8B8,D3DPOOL_DEFAULT,map,nullptr))) return false;
    }
    if(!shadow_depth_ && FAILED(device_->CreateDepthStencilSurface(size,size,D3DFMT_D16,
            D3DMULTISAMPLE_NONE,0,TRUE,&shadow_depth_,nullptr))) return false;
    const auto& d=sun_dir_;
    const float h=std::sqrt(d.x*d.x+d.z*d.z);
    const Vec3 up=h>1.e-6f ? Vec3{-d.x*d.y/h,h,-d.z*d.y/h} : Vec3{0,0,1};
    constexpr float distance=100.f;
    const Vec3 eye{center.x-distance*d.x,center.y-distance*d.y,center.z-distance*d.z};
    auto p=makePerspectiveFovLH(1.f,1.f,.1f,1000.f);
    p._11=p._22=distance/radius;
    const auto vp=mulD3DMatrix(viewFromAxesLH(eye,d,up),p);
    std::memcpy(shadow_vp_.m,&vp,sizeof(vp));

    IDirect3DSurface9* dest=nullptr;
    device_->SetTexture(7,nullptr);
    device_->SetTexture(0,nullptr);
    if(FAILED(shadow_temp_->GetSurfaceLevel(0,&dest))) return false;
    HRESULT result=device_->GetRenderTarget(0,&shadow_restore_);
    if(SUCCEEDED(result)) result=device_->GetDepthStencilSurface(&saved_depth_);
    if(SUCCEEDED(result)) result=device_->SetRenderTarget(0,dest);
    if(SUCCEEDED(result)) result=device_->SetDepthStencilSurface(shadow_depth_);
    dest->Release();
    if(FAILED(result)) {
        if(shadow_restore_) {
            device_->SetRenderTarget(0,shadow_restore_);
            shadow_restore_->Release();
            shadow_restore_=nullptr;
        }
        if(saved_depth_) { saved_depth_->Release(); saved_depth_=nullptr; }
        ++draw_errors_;
        return false;
    }
    device_->Clear(0,nullptr,D3DCLEAR_TARGET|D3DCLEAR_ZBUFFER,0,1,0);
    device_->SetRenderState(D3DRS_ZENABLE,TRUE);
    device_->SetRenderState(D3DRS_ZWRITEENABLE,TRUE);
    device_->SetRenderState(D3DRS_ALPHABLENDENABLE,FALSE);
    device_->SetRenderState(D3DRS_ALPHATESTENABLE,FALSE);
    device_->SetRenderState(D3DRS_COLORWRITEENABLE,15);
    device_->SetVertexDeclaration(geo_vdecl_);
    device_->SetVertexShader(scene_vs_);
    device_->SetPixelShader(shadow_ps_);
    return true;
}

void RenderD3D9::addShadowCaster(const GpuMesh* mesh,const Mat4& transform) {
    if(!shadow_restore_ || !mesh || !mesh->vb || !mesh->ib) return;
    D3DMATRIX world{},vp{};
    std::memcpy(&world,transform.m,sizeof(world));
    std::memcpy(&vp,shadow_vp_.m,sizeof(vp));
    const auto wvp=mulD3DMatrix(world,vp);
    device_->SetVertexShaderConstantF(0,&wvp._11,4);
    device_->SetVertexShaderConstantF(4,&world._11,4);
    device_->SetStreamSource(0,mesh->vb,0,sizeof(GeoVertex));
    device_->SetIndices(mesh->ib);
    const auto* v=transform.m;
    const float det=v[0]*(v[5]*v[10]-v[6]*v[9])+v[1]*(v[6]*v[8]-v[4]*v[10])+v[2]*(v[4]*v[9]-v[5]*v[8]);
    // Cast the opaque interior first. Glass adds its own coverage on top
    // of the interior instead of punching a hole in the depth buffer.
    device_->SetRenderState(D3DRS_SRCBLEND,D3DBLEND_ONE);
    device_->SetRenderState(D3DRS_DESTBLEND,D3DBLEND_SRCALPHA);
    for(bool translucent:{false,true}) {
        for(const auto& b:mesh->batches) {
            if (b.alpha_blend!=translucent) continue;
            const float cast[4]={b.opacity,float(b.alpha_opacity),0,0};
            device_->SetRenderState(D3DRS_ALPHABLENDENABLE,translucent);
            device_->SetPixelShaderConstantF(0,cast,1);
            auto* diffuse=b.alpha_opacity ? findD3DTexture(b.texture_name) : nullptr;
            device_->SetTexture(0,diffuse ? diffuse : white_fallback_tex_);
            device_->SetRenderState(D3DRS_CULLMODE,b.cull_back_faces ? (det<0 ? D3DCULL_CW:D3DCULL_CCW) : D3DCULL_NONE);
            if(FAILED(device_->DrawIndexedPrimitive(D3DPT_TRIANGLELIST,0,0,mesh->vertex_count,b.index_start,b.tri_count)))
                ++draw_errors_;
        }
    }
}

void RenderD3D9::endCarShadow() {
    if(!shadow_restore_) return;
    device_->SetRenderState(D3DRS_ALPHABLENDENABLE,FALSE);
    device_->SetRenderState(D3DRS_ZENABLE,FALSE);
    device_->SetRenderState(D3DRS_ZWRITEENABLE,FALSE);
    device_->SetRenderState(D3DRS_CULLMODE,D3DCULL_NONE);
    device_->SetSamplerState(0,D3DSAMP_ADDRESSU,D3DTADDRESS_CLAMP);
    device_->SetSamplerState(0,D3DSAMP_ADDRESSV,D3DTADDRESS_CLAMP);
    postPass(shadow_temp_,shadow_mask_,shadow_filter_,.8f/512,0,0);
    postPass(shadow_mask_,shadow_temp_,shadow_filter_,1.2f/512,0,0);
    postPass(shadow_temp_,shadow_mask_,shadow_filter_,1.6f/512,0,0);
    device_->SetTexture(0,nullptr);
    if(FAILED(device_->SetRenderTarget(0,shadow_restore_))) ++draw_errors_;
    if(FAILED(device_->SetDepthStencilSurface(saved_depth_))) ++draw_errors_;
    saved_depth_->Release();
    saved_depth_=nullptr;
    shadow_restore_->Release();
    shadow_restore_=nullptr;
    device_->SetRenderState(D3DRS_ZENABLE,TRUE);
    device_->SetRenderState(D3DRS_ZWRITEENABLE,TRUE);
    device_->SetVertexShader(nullptr);
    device_->SetPixelShader(nullptr);
    device_->SetSamplerState(0,D3DSAMP_ADDRESSU,D3DTADDRESS_WRAP);
    device_->SetSamplerState(0,D3DSAMP_ADDRESSV,D3DTADDRESS_WRAP);
    device_->SetSamplerState(7,D3DSAMP_MINFILTER,D3DTEXF_LINEAR);
    device_->SetSamplerState(7,D3DSAMP_MAGFILTER,D3DTEXF_LINEAR);
    device_->SetSamplerState(7,D3DSAMP_ADDRESSU,D3DTADDRESS_CLAMP);
    device_->SetSamplerState(7,D3DSAMP_ADDRESSV,D3DTADDRESS_CLAMP);
    device_->SetPixelShaderConstantF(23,shadow_vp_.m,4);
    shadow_ready_=true;
}

void RenderD3D9::renderSkybox() {
    if (!device_ || !sky_mesh_ || !sky_mesh_->vb || !sky_mesh_->ib || !findD3DCubeTexture("envmap_rgb")) return;
    device_->SetRenderState(D3DRS_ZENABLE,TRUE);
    device_->SetRenderState(D3DRS_ZWRITEENABLE,FALSE);
    device_->SetRenderState(D3DRS_ALPHABLENDENABLE,FALSE);
    Mat4 world;
    world.m[0]=world.m[5]=world.m[10]=std::clamp(sky_scale_,100.f,3000.f);
    for(const auto& batch:sky_mesh_->batches) drawSurface(*sky_mesh_,batch,world,false,true);
    device_->SetRenderState(D3DRS_ZENABLE,TRUE);
    device_->SetRenderState(D3DRS_ZWRITEENABLE,TRUE);
}

void RenderD3D9::drawSurface(const GpuMesh& m, const GeoSubmeshBatch& b,
                              const Mat4& world_mat, bool dynamic, bool sky) {
    const auto* r = &b;
    const auto index = size_t(r - m.batches.data());
    if (dynamic && b.part=="chassis") {
        // Paired on/off groups occupy the same surface on the Frunze car.
        auto selected = [&](const char* prefix,bool on) {
            if (b.variant.rfind(prefix,0)!=0) return true;
            const auto suffix=b.variant.find_last_of('_');
            return suffix==std::string::npos || (b.variant.substr(suffix+1)=="on")==on;
        };
        const int lamp=signal_==0 ? turn_lamp_ : (std::fmod(frame_time_sec_,1.f)<.5f ? int(signal_) : 0);
        if (!selected("stopsignals_",brake_) || !selected("backsignals_",reverse_) ||
            !selected("leftsignals_",lamp<0) || !selected("rightsignals_",lamp>0) ||
            !selected("backlights_",lights_) || !selected("headlights_",lights_)) return;
    }
    auto* rgb = m.lightmaps[index].first;
    auto* lum = m.lightmaps[index].second;
    auto* diffuse = findD3DTexture(b.texture_name);
    auto* detail = findD3DTexture(b.detail_name);
    if(b.is_water && !wave_frames_.empty()) {
        // The 25 wave maps make up one second. Frame zero is the
        // regular material texture, the other planes follow it in file order.
        const auto count=wave_frames_.size()+1;
        const size_t frame=static_cast<size_t>(frame_time_sec_*float(count))%count;
        if(frame) diffuse = wave_frames_[frame-1];
    }
    const std::string name = dynamic && indoor_ ? normalize_stem(b.texture_name) : std::string{};
    const bool indoor=indoor_;
    const bool probe = dynamic && !capturing_cube_ && have_cube_;
    const bool lamp = name.find("light")!=std::string::npos || name.find("lamp")!=std::string::npos;
    D3DMATRIX world{};
    std::memcpy(&world,world_mat.m,sizeof(world));
    const auto view = viewFromAxesLH(sky ? Vec3{} : cam_eye_,cam_forward_,cam_up_);
    auto proj = capturing_cube_ ? makePerspectiveFovLH(1.57079633f,1.f,.10f,10000.f)
                                      : makePerspectiveFovLH(cam_fov_x_rad_, float(width_)/height_,cam_near_,cam_far_);
    if(capturing_water_) {
        proj._11/=1.5f;
        proj._22/=1.5f;
    }
    const auto wvp = mulD3DMatrix(mulD3DMatrix(world,view),proj);
    device_->SetVertexShaderConstantF(0,&wvp._11,4);
    device_->SetVertexShaderConstantF(4,&world._11,4);
    constexpr float invPi=.31830988618f;
    const float kd=b.diffuse*invPi;
    const auto& a=active_lights_;
    const float vs[][4] = {
        {a[1].position.x,a[1].position.y,a[1].position.z,0},
        {a[2].position.x,a[2].position.y,a[2].position.z,0},
        {a[3].position.x,a[3].position.y,a[3].position.z,0},
        {a[1].color.x,a[1].color.y,a[1].color.z,0},
        {a[2].color.x,a[2].color.y,a[2].color.z,0},
        {a[3].color.x,a[3].color.y,a[3].color.z,0},
        {float(dynamic),float(indoor),kd,0},
        {-sun_dir_.x,-sun_dir_.y,-sun_dir_.z,0},
        {direct_hdr_.x,direct_hdr_.y,direct_hdr_.z,0}
    };
    device_->SetVertexShaderConstantF(8,&vs[0][0],9);
    const float exposure = (capturing_cube_ || capturing_water_) ? 1.f/256 : 1.f;
    const float constants[][4] = {
        {sky?0.f:cam_eye_.x,sky?0.f:cam_eye_.y,sky?0.f:cam_eye_.z,float(indoor)},
        {-sun_dir_.x,-sun_dir_.y,-sun_dir_.z,0},
        {float(dynamic),float(rgb && lum),float(detail!=nullptr),b.opacity},
        {b.reflectivity,float(b.reflect),float(b.lightmap_uv_set),float(b.is_water)},
        {player_pos_.x,player_pos_.z,std::sin(player_yaw_),std::cos(player_yaw_)},
        {player_pos_.y,float(lights_),signal_,frame_time_sec_},
        {0,float(lamp && lights_),float(lamp),float(probe)},
        {float(m.receives_sun_shadow),float(!diffuse),0,float(b.alpha_gloss)},
        {float(b.detail_uv_set),float(b.alpha_mask),float(b.alpha_blend),exposure},
        {0,0,0,float(shadow_ready_ && !capturing_cube_ && !capturing_water_ && !measuring_)},
        {a[0].position.x,a[0].position.y,a[0].position.z,kd},
        {a[0].color.x,a[0].color.y,a[0].color.z,0},
        {a[0].attenuation.x,a[0].attenuation.y,a[0].attenuation.z,0},
        {b.spec_color.x,b.spec_color.y,b.spec_color.z,b.specular},
        {b.emit_color.x,b.emit_color.y,b.emit_color.z,dynamic?b.emission:b.emission*invPi},
        {ambient_hdr_.x,ambient_hdr_.y,ambient_hdr_.z,0},
        {indoor ? exposure_.total()*.002f : exposure_.cones, exposure_.scotopicScale(),float(measuring_),0},
        {direct_hdr_.x,direct_hdr_.y,direct_hdr_.z,float(b.alpha_opacity)},
        {b.diffuse_color.x,b.diffuse_color.y,b.diffuse_color.z,1.f/b.bump_scale}
    };
    device_->SetPixelShaderConstantF(0,&constants[0][0],19);
    if(b.is_water) device_->SetPixelShaderConstantF(19,reflection_vp_.m,4);
    device_->SetVertexDeclaration(geo_vdecl_);
    device_->SetVertexShader(scene_vs_);
    device_->SetPixelShader(sky ? sky_ps_ : scene_ps_);
    device_->SetTexture(0,diffuse ? diffuse : white_fallback_tex_);
    device_->SetTexture(1,detail ? detail : neutral_detail_tex_);
    device_->SetTexture(2,rgb ? rgb : white_fallback_tex_);
    device_->SetTexture(3,lum ? lum : white_fallback_tex_);
    device_->SetTexture(4,probe ? reflection_ : findD3DCubeTexture("envmap_rgb"));
    device_->SetTexture(5,findD3DCubeTexture("envmap_l16"));
    device_->SetTexture(7,shadow_ready_ ? shadow_mask_ : nullptr);
    DWORD cull=D3DCULL_NONE;
    if (b.cull_back_faces && !sky) {
        const auto* v=world_mat.m;
        const float det=v[0]*(v[5]*v[10]-v[6]*v[9])+v[1]*(v[6]*v[8]-v[4]*v[10])+v[2]*(v[4]*v[9]-v[5]*v[8]);
        cull=det<0 ? D3DCULL_CW : D3DCULL_CCW;
    }
    device_->SetRenderState(D3DRS_CULLMODE,cull);
    device_->SetStreamSource(0,m.vb,0,sizeof(GeoVertex));
    device_->SetIndices(m.ib);
    if (SUCCEEDED(device_->DrawIndexedPrimitive(D3DPT_TRIANGLELIST,0,0,m.vertex_count,b.index_start,b.tri_count))) {
        if (dynamic) ++moving_draws_; else ++static_draws_;
    } else ++draw_errors_;
    device_->SetRenderState(D3DRS_CULLMODE,D3DCULL_NONE);
    device_->SetVertexShader(nullptr);
    device_->SetPixelShader(nullptr);
}

void RenderD3D9::drawGpuMesh(const GpuMesh& m,const Mat4& world_mat,bool dynamic,bool alpha_pass,const BodyDamage* damage) {
    if (!device_ || !m.vb || !m.ib) return;
    for (const auto& b:m.batches) {
        const bool blended=b.alpha_blend && !b.alpha_mask;
        if (b.is_skybox || b.is_water || (dynamic && blended!=alpha_pass)) continue;
        if(b.damage_slot>=0 && b.damage_mesh!=(damage?damage->mesh(b.damage_slot):0))continue;
        // Mask testing happens in HLSL before alpha is reused for HDR excess.
        // Static meshes retain exporter order even across changes of
        // technique. The exposure pass writes depth for glass as well.
        if (blended && !dynamic) {
            device_->SetRenderState(D3DRS_ALPHABLENDENABLE,TRUE);
            device_->SetRenderState(D3DRS_SRCBLEND,D3DBLEND_ONE);
            device_->SetRenderState(D3DRS_DESTBLEND,D3DBLEND_SRCALPHA);
        }
        const bool preserve_alpha=b.alpha_mask || (blended && !dynamic);
        if (preserve_alpha) device_->SetRenderState(D3DRS_COLORWRITEENABLE,7);
        drawSurface(m,b,world_mat,dynamic,false);
        if (preserve_alpha) device_->SetRenderState(D3DRS_COLORWRITEENABLE,15);
        if (blended && !dynamic) device_->SetRenderState(D3DRS_ALPHABLENDENABLE,FALSE);
    }
}

// The garage reranks its lamps per mesh. Front and rear wheels can
// have different fourth lights even while the body list is unchanged.
// The brightest is evaluated per pixel and the other three per vertex.
void RenderD3D9::updatePointLights(const Mat4& world,Vec3 center) {
    const auto* m=world.m;
    // Rotate before adding translation. A rounded partial sum can
    // change fourth place between nearby lamps.
    const Vec3 origin{center.x*m[0]+center.y*m[4]+center.z*m[8]+m[12],
                      center.x*m[1]+center.y*m[5]+center.z*m[9]+m[13],
                      center.x*m[2]+center.y*m[6]+center.z*m[10]+m[14]};
    active_lights_={};
    float scores[4]={};
    for (const auto& light:point_lights_) {
        const auto& p=light.position;
        const auto& c=light.color;
        const auto& a=light.attenuation;
        float x=p.x-origin.x,y=p.y-origin.y,z=p.z-origin.z;
        float r2=x*x+y*y+z*z;
        float score=std::max({c.x,c.y,c.z})/std::max(.01f,a.x+a.y*std::sqrt(r2)+a.z*r2);
        for(int i=0;i<4;i++) if (score>scores[i]) {
            for(int j=3;j>i;j--) {
                active_lights_[j]=active_lights_[j-1];
                scores[j]=scores[j-1];
            }
            scores[i]=score;
            active_lights_[i]=light;
            break;
        }
    }
}

// Fill all six faces on creation, then refresh one face per frame. The
// probe excludes the player and uses 1/256 exposure to preserve bright lights.
void RenderD3D9::refreshReflection() {
    if (!reflection_) {
        // A 16-bit UNORM target keeps 8 bits of precision even at 1/256
        // exposure. Never bind the 8-bit scene target as the probe.
        const UINT edge=std::min({512u,width_,height_});
        for (auto fmt:{D3DFMT_A16B16G16R16,D3DFMT_A16B16G16R16F}) {
            if(SUCCEEDED(device_->CreateCubeTexture(edge,1,D3DUSAGE_RENDERTARGET,
                                  fmt,D3DPOOL_DEFAULT,&reflection_,nullptr))) break;
        }
        if(!reflection_) { ++draw_errors_; return; }
    }
    IDirect3DSurface9* saved = nullptr;
    if (FAILED(device_->GetRenderTarget(0,&saved))) return;
    const Vec3 old_eye=cam_eye_,old_forward=cam_forward_,old_up=cam_up_;
    const auto before=static_draws_;
    constexpr Vec3 directions[]={{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
    device_->SetTexture(4,nullptr);
    cam_eye_ = indoor_ ? probe_origin_ : player_pos_;
    capturing_cube_=true;
    bool ok=true;
    // The first player tick follows three warm-up faces in both demos.
    // Seed all six on creation. Continue in the measured -Y,+Z,-Z,+X,-X,+Y order.
    if(!have_cube_)reflection_face_=D3DCUBEMAP_FACE_NEGATIVE_Y;
    const int count=have_cube_ ? 1 : 6;
    for (int i=0;i<count;++i) {
        const int face=reflection_face_;
        reflection_face_=(reflection_face_+1)%6;
        IDirect3DSurface9* dst=nullptr;
        if (FAILED(reflection_->GetCubeMapSurface(D3DCUBEMAP_FACES(face),0,&dst))) {ok=false;break;}
        const HRESULT result=device_->SetRenderTarget(0,dst);
        dst->Release();
        if (FAILED(result)) {ok=false;break;}
        const auto d=directions[face];
        cam_forward_=d;
        cam_up_ = d.y!=0 ? Vec3{0,0,-d.y} : Vec3{0,1,0};
        device_->Clear(0,nullptr,D3DCLEAR_TARGET|D3DCLEAR_ZBUFFER,0,1.f,0);
        renderWorldMeshes();
    }
    if (FAILED(device_->SetRenderTarget(0,saved))) ++draw_errors_;
    saved->Release();
    device_->Clear(0,nullptr,D3DCLEAR_ZBUFFER,0,1.f,0);
    static_draws_=before;
    cam_eye_=old_eye;cam_forward_=old_forward;cam_up_=old_up;
    have_cube_=ok;
    capturing_cube_=false;
}

void RenderD3D9::renderWorldMeshes() {
#ifdef _WIN32
    if (!device_) return;
    Mat4 ident_mat{};

    // Hard cutouts write depth with no blending, like generalMtl ALPHA=MASK.
    device_->SetRenderState(D3DRS_ALPHAREF,127);
    device_->SetRenderState(D3DRS_ALPHAFUNC,D3DCMP_GREATER);
    device_->SetRenderState(D3DRS_ALPHABLENDENABLE, FALSE);
    device_->SetRenderState(D3DRS_ALPHATESTENABLE, FALSE);
    device_->SetRenderState(D3DRS_ZWRITEENABLE, TRUE);
    // The panoramic layer is larger than the sky cube. Its depth is
    // tested when the cube is drawn, so distant scenery beyond a face
    // is replaced by the sky. Street sectors are submitted afterwards.
    const auto panorama=[&](const WorldMeshInstance& inst) {
        return sky_mesh_ && inst.mesh->bbox_radius > sky_scale_*sky_mesh_->bbox_radius;
    };
    device_->SetRenderState(D3DRS_ZENABLE,TRUE);
    for(const auto& inst : world_instances_)
        if(inst.mesh && panorama(inst))
            drawGpuMesh(*inst.mesh,inst.has_identity_mat ? ident_mat : inst.world_mat,false,false);
    renderSkybox();
    for (const auto& inst : world_instances_) {
        if (!inst.mesh || panorama(inst)) continue;
        drawGpuMesh(*inst.mesh, inst.has_identity_mat ? ident_mat : inst.world_mat, false, false);
    }

#endif
}

void RenderD3D9::refreshWaterReflection() {
    // The river is flat. Mirror the eye across its actual exported height
    // and widen the field of view to allow the wave normals to bend the rays.
    if (!water_mesh_ || (water_age_++ % 4)!=0) return;
    if (!water_reflection_) {
        const UINT edge=std::min({512u,width_,height_});
        for (auto fmt:{D3DFMT_A16B16G16R16,D3DFMT_A16B16G16R16F}) {
            if(SUCCEEDED(device_->CreateTexture(edge,edge,1,D3DUSAGE_RENDERTARGET,fmt,
                                      D3DPOOL_DEFAULT,&water_reflection_,nullptr))) break;
        }
        if(!water_reflection_) { ++draw_errors_; return; }
    }
    IDirect3DSurface9* saved=nullptr;
    IDirect3DSurface9* dst=nullptr;
    if (FAILED(device_->GetRenderTarget(0,&saved))) { ++draw_errors_;return; }
    device_->SetTexture(6,nullptr);
    if (FAILED(water_reflection_->GetSurfaceLevel(0,&dst)) || FAILED(device_->SetRenderTarget(0,dst))) {
        if(dst)dst->Release();
        saved->Release();
        ++draw_errors_;
        return;
    }
    dst->Release();
    const float plane=water_mesh_->bbox_center.y+water_mat_.m[13];
    const auto eye=cam_eye_,forward=cam_forward_,up=cam_up_;
    cam_eye_.y=2*plane-eye.y;
    cam_forward_.y=-forward.y;
    cam_up_={-up.x,up.y,-up.z};
    const auto view=viewFromAxesLH(cam_eye_,cam_forward_,cam_up_);
    auto proj=makePerspectiveFovLH(cam_fov_x_rad_,float(width_)/height_,cam_near_,cam_far_);
    proj._11/=1.5f;
    proj._22/=1.5f;
    const auto vp=mulD3DMatrix(view,proj);
    std::memcpy(reflection_vp_.m,&vp,sizeof(vp));
    const auto before=static_draws_;
    capturing_water_=true;
    device_->Clear(0,nullptr,D3DCLEAR_TARGET|D3DCLEAR_ZBUFFER,0,1,0);
    renderWorldMeshes();
    capturing_water_=false;
    if(FAILED(device_->SetRenderTarget(0,saved))) ++draw_errors_;
    saved->Release();
    device_->Clear(0,nullptr,D3DCLEAR_ZBUFFER,0,1,0);
    cam_eye_=eye;cam_forward_=forward;cam_up_=up;
    static_draws_=before;
}

void RenderD3D9::renderWater(float elapsed_sec) {
    (void)elapsed_sec;
    if (!device_ || !water_mesh_ || !water_mesh_->vb || !water_mesh_->ib || !water_reflection_)return;
    device_->SetRenderState(D3DRS_ALPHABLENDENABLE,FALSE);
    device_->SetRenderState(D3DRS_ZWRITEENABLE,TRUE);
    device_->SetSamplerState(6,D3DSAMP_ADDRESSU,D3DTADDRESS_CLAMP);
    device_->SetSamplerState(6,D3DSAMP_ADDRESSV,D3DTADDRESS_CLAMP);
    device_->SetTexture(6,water_reflection_);
    for(const auto& b:water_mesh_->batches) drawSurface(*water_mesh_,b,water_mat_,false,false);
    device_->SetTexture(6,nullptr);
}

void RenderD3D9::renderSkidMarks() {
#ifdef _WIN32
    if (!device_)return;
    size_t count=0;
    for(const auto& track:traces_) count+=track.segments.size()+track.fading.size();
    if(!count)return;

    D3DMATRIX ident{};
    ident._11 = ident._22 = ident._33 = ident._44 = 1.0f;
    device_->SetTransform(D3DTS_WORLD, &ident);

    auto* tread=findD3DTexture(trace_image_);
    if(!tread){++draw_errors_;return;}
    device_->SetRenderState(D3DRS_ZENABLE,TRUE);
    device_->SetRenderState(D3DRS_CULLMODE,D3DCULL_NONE);
    constexpr float bias=-.0001f;
    DWORD bits=0;
    std::memcpy(&bits,&bias,sizeof(bits));
    device_->SetRenderState(D3DRS_DEPTHBIAS,bits);
    device_->SetSamplerState(0,D3DSAMP_MAGFILTER,D3DTEXF_LINEAR);
    device_->SetSamplerState(0,D3DSAMP_MINFILTER,D3DTEXF_LINEAR);
    device_->SetSamplerState(0,D3DSAMP_MIPFILTER,D3DTEXF_LINEAR);
    device_->SetSamplerState(0,D3DSAMP_ADDRESSU,D3DTADDRESS_WRAP);
    device_->SetSamplerState(0,D3DSAMP_ADDRESSV,D3DTADDRESS_WRAP);
    device_->SetVertexShader(nullptr);
    device_->SetPixelShader(nullptr);
    device_->SetTexture(0,tread);
    device_->SetTexture(1,nullptr);
    device_->SetTextureStageState(0,D3DTSS_COLOROP,D3DTOP_SELECTARG1);
    device_->SetTextureStageState(0,D3DTSS_COLORARG1,D3DTA_TEXTURE);
    device_->SetTextureStageState(0,D3DTSS_ALPHAOP,D3DTOP_MODULATE);
    device_->SetTextureStageState(0,D3DTSS_ALPHAARG1,D3DTA_TEXTURE);
    device_->SetTextureStageState(0,D3DTSS_ALPHAARG2,D3DTA_DIFFUSE);
    device_->SetTextureStageState(1,D3DTSS_COLOROP,D3DTOP_DISABLE);
    device_->SetRenderState(D3DRS_LIGHTING,FALSE);
    device_->SetRenderState(D3DRS_ZWRITEENABLE,FALSE);
    device_->SetRenderState(D3DRS_COLORWRITEENABLE,7);
    device_->SetRenderState(D3DRS_ALPHATESTENABLE,FALSE);
    device_->SetRenderState(D3DRS_ALPHABLENDENABLE,TRUE);
    device_->SetRenderState(D3DRS_SRCBLEND,D3DBLEND_SRCALPHA);
    device_->SetRenderState(D3DRS_DESTBLEND,D3DBLEND_INVSRCALPHA);
    device_->SetFVF(SKID_D3D_FVF);

    std::vector<SkidVertex> vertices;
    vertices.reserve(count*6);
    auto vertex=[&](Vec3 p,float a,float u,float v) {
        const auto color=D3DCOLOR_ARGB(static_cast<unsigned>(a*255.f),255,255,255);
        vertices.push_back({p.x,p.y,p.z,color,u,v});
    };
    for(size_t i=0;i<traces_.size();++i) {
        // Both samplers in the demos use the same atlas. Only the first
        // quarter is selected for road rubber, mirrored on the left tyres.
        const float u0=trace_start_+((i&1)?0.f:trace_width_);
        const float u1=trace_start_+((i&1)?trace_width_:0.f);
        for(const auto* part:{&traces_[i].segments,&traces_[i].fading})
            for(const auto& q:*part) {
                vertex(q.p0,q.previous_alpha,u0,q.previous_v);
                vertex(q.p2,q.alpha,u0,q.v);
                vertex(q.p3,q.alpha,u1,q.v);
                vertex(q.p0,q.previous_alpha,u0,q.previous_v);
                vertex(q.p3,q.alpha,u1,q.v);
                vertex(q.p1,q.previous_alpha,u1,q.previous_v);
            }
    }
    if(FAILED(device_->DrawPrimitiveUP(D3DPT_TRIANGLELIST,static_cast<UINT>(vertices.size()/3),
                                       vertices.data(),sizeof(SkidVertex))))++draw_errors_;
    device_->SetRenderState(D3DRS_DEPTHBIAS,0);
    device_->SetRenderState(D3DRS_ZWRITEENABLE, TRUE);
    device_->SetRenderState(D3DRS_ALPHABLENDENABLE, FALSE);
    device_->SetRenderState(D3DRS_LIGHTING, TRUE);
#endif
}

void RenderD3D9::renderDynamicMesh(const GpuMesh* mesh, const Mat4& world_mat,const BodyDamage* damage) {
#ifdef _WIN32
    if (!device_ || !mesh) return;

    device_->SetRenderState(D3DRS_ALPHABLENDENABLE, FALSE);
    device_->SetRenderState(D3DRS_ALPHATESTENABLE, FALSE);
    device_->SetRenderState(D3DRS_ZWRITEENABLE, TRUE);
    if(lamps_loaded_)updatePointLights(world_mat,mesh->bbox_center);
    // Previous passes (such as wheel traces) preserve the alpha plane.
    // Opaque car paint must write its HDR overflow for the glow pass.
    device_->SetRenderState(D3DRS_COLORWRITEENABLE,15);
    drawGpuMesh(*mesh, world_mat, true, false,damage);

    device_->SetRenderState(D3DRS_ALPHABLENDENABLE, TRUE);
    device_->SetRenderState(D3DRS_SRCBLEND, D3DBLEND_ONE);
    device_->SetRenderState(D3DRS_DESTBLEND, D3DBLEND_SRCALPHA);
    device_->SetRenderState(D3DRS_COLORWRITEENABLE,7);
    drawGpuMesh(*mesh, world_mat, true, true,damage);
    device_->SetRenderState(D3DRS_COLORWRITEENABLE,15);
    device_->SetRenderState(D3DRS_ZWRITEENABLE, TRUE);
    device_->SetRenderState(D3DRS_ALPHABLENDENABLE, FALSE);
    device_->SetRenderState(D3DRS_COLORWRITEENABLE,15);
#else
    (void)mesh; (void)world_mat;
#endif
}

void RenderD3D9::renderTrafficLights(const std::vector<TrafficLightLampVisual>& lamps) {
#ifdef _WIN32
    if (!device_ || lamps.empty()) return;

    D3DMATRIX ident{};
    ident._11 = ident._22 = ident._33 = ident._44 = 1.0f;
    device_->SetTransform(D3DTS_WORLD, &ident);

    // Camera billboard right & up axes
    Vec3 fwd=cam_forward_;
    float fl = std::sqrt(fwd.x * fwd.x + fwd.y * fwd.y + fwd.z * fwd.z);
    if (fl > 1e-4f) { fwd.x /= fl; fwd.y /= fl; fwd.z /= fl; }
    Vec3 rgt{cam_up_.y * fwd.z - cam_up_.z * fwd.y, 0.0f, cam_up_.x * fwd.y - cam_up_.y * fwd.x};
    float rl = std::sqrt(rgt.x * rgt.x + rgt.z * rgt.z);
    if (rl > 1e-4f) { rgt.x /= rl; rgt.z /= rl; }
    else rgt = {1.0f, 0.0f, 0.0f};
    Vec3 up{0.0f, 1.0f, 0.0f};

    device_->SetVertexShader(nullptr);
    device_->SetPixelShader(nullptr);
    device_->SetTexture(0, smoke_tex_ ? smoke_tex_ : white_fallback_tex_);
    device_->SetTexture(1, nullptr);
    device_->SetTextureStageState(0, D3DTSS_COLOROP, D3DTOP_MODULATE);
    device_->SetTextureStageState(0, D3DTSS_COLORARG1, D3DTA_TEXTURE);
    device_->SetTextureStageState(0, D3DTSS_COLORARG2, D3DTA_DIFFUSE);
    device_->SetTextureStageState(0, D3DTSS_ALPHAOP, D3DTOP_MODULATE);
    device_->SetTextureStageState(0, D3DTSS_ALPHAARG1, D3DTA_TEXTURE);
    device_->SetTextureStageState(0, D3DTSS_ALPHAARG2, D3DTA_DIFFUSE);
    device_->SetTextureStageState(1, D3DTSS_COLOROP, D3DTOP_DISABLE);

    // Additive HDR flare so red/yellow/green signals bloom cleanly through glowScr_5!
    device_->SetRenderState(D3DRS_LIGHTING, FALSE);
    device_->SetRenderState(D3DRS_ZWRITEENABLE, FALSE);
    device_->SetRenderState(D3DRS_ALPHABLENDENABLE, TRUE);
    device_->SetRenderState(D3DRS_SRCBLEND, D3DBLEND_SRCALPHA);
    device_->SetRenderState(D3DRS_DESTBLEND, D3DBLEND_ONE);
    device_->SetFVF(SKID_D3D_FVF);

    static std::vector<SkidVertex> verts;
    verts.clear();
    verts.reserve(lamps.size() * 6);
    for (const auto& l : lamps) {
        float r = l.radius;
        Vec3 p0{l.pos.x - rgt.x * r + up.x * r, l.pos.y + r, l.pos.z - rgt.z * r + up.z * r};
        Vec3 p1{l.pos.x + rgt.x * r + up.x * r, l.pos.y + r, l.pos.z + rgt.z * r + up.z * r};
        Vec3 p2{l.pos.x - rgt.x * r - up.x * r, l.pos.y - r, l.pos.z - rgt.z * r - up.z * r};
        Vec3 p3{l.pos.x + rgt.x * r - up.x * r, l.pos.y - r, l.pos.z + rgt.z * r - up.z * r};
        SkidVertex v0{p0.x, p0.y, p0.z, l.argb_color, 0.0f, 0.0f};
        SkidVertex v1{p1.x, p1.y, p1.z, l.argb_color, 1.0f, 0.0f};
        SkidVertex v2{p2.x, p2.y, p2.z, l.argb_color, 0.0f, 1.0f};
        SkidVertex v3{p3.x, p3.y, p3.z, l.argb_color, 1.0f, 1.0f};
        verts.push_back(v0); verts.push_back(v1); verts.push_back(v2);
        verts.push_back(v2); verts.push_back(v1); verts.push_back(v3);
    }

    if (!verts.empty()) {
        device_->DrawPrimitiveUP(D3DPT_TRIANGLELIST,
                                 static_cast<UINT>(verts.size() / 3),
                                 verts.data(), sizeof(SkidVertex));
    }

    device_->SetRenderState(D3DRS_DESTBLEND, D3DBLEND_INVSRCALPHA);
    device_->SetRenderState(D3DRS_ZWRITEENABLE, TRUE);
    device_->SetRenderState(D3DRS_ALPHABLENDENABLE, FALSE);
    device_->SetRenderState(D3DRS_LIGHTING, TRUE);
#else
    (void)lamps;
#endif
}

void RenderD3D9::renderSmokeParticles(const std::vector<SmokeParticleSprite>& particles) {
#ifdef _WIN32
    if (!device_ || particles.empty()) return;

    D3DMATRIX ident{};
    ident._11 = ident._22 = ident._33 = ident._44 = 1.0f;
    device_->SetTransform(D3DTS_WORLD, &ident);

    D3DMATRIX view = viewFromAxesLH(cam_eye_, cam_forward_, cam_up_);
    Vec3 cam_rgt{view._11, view._21, view._31};
    Vec3 cam_up_v{view._12, view._22, view._32};

    device_->SetVertexShader(nullptr);
    device_->SetPixelShader(nullptr);
    device_->SetTexture(0, smoke_tex_ ? smoke_tex_ : white_fallback_tex_);
    device_->SetTexture(1, nullptr);
    device_->SetTextureStageState(0, D3DTSS_COLOROP, D3DTOP_MODULATE);
    device_->SetTextureStageState(0, D3DTSS_COLORARG1, D3DTA_TEXTURE);
    device_->SetTextureStageState(0, D3DTSS_COLORARG2, D3DTA_DIFFUSE);
    device_->SetTextureStageState(0, D3DTSS_ALPHAOP, D3DTOP_MODULATE);
    device_->SetTextureStageState(0, D3DTSS_ALPHAARG1, D3DTA_TEXTURE);
    device_->SetTextureStageState(0, D3DTSS_ALPHAARG2, D3DTA_DIFFUSE);
    device_->SetTextureStageState(1, D3DTSS_COLOROP, D3DTOP_DISABLE);

    device_->SetRenderState(D3DRS_LIGHTING, FALSE);
    device_->SetRenderState(D3DRS_ZWRITEENABLE, FALSE);
    device_->SetRenderState(D3DRS_COLORWRITEENABLE,7);
    device_->SetRenderState(D3DRS_ALPHABLENDENABLE, TRUE);
    device_->SetRenderState(D3DRS_SRCBLEND, D3DBLEND_SRCALPHA);
    device_->SetRenderState(D3DRS_DESTBLEND, D3DBLEND_INVSRCALPHA);
    device_->SetFVF(SKID_D3D_FVF);

    static std::vector<SkidVertex> verts;
    verts.clear();
    verts.reserve(particles.size() * 6);
    for (const auto& p : particles) {
        if (p.alpha <= 0.01f) continue;
        float c = std::cos(p.angle) * p.radius;
        float s = std::sin(p.angle) * p.radius;
        Vec3 rx{cam_rgt.x * c - cam_up_v.x * s, cam_rgt.y * c - cam_up_v.y * s, cam_rgt.z * c - cam_up_v.z * s};
        Vec3 ry{cam_rgt.x * s + cam_up_v.x * c, cam_rgt.y * s + cam_up_v.y * c, cam_rgt.z * s + cam_up_v.z * c};

        uint8_t a = static_cast<uint8_t>(std::clamp(p.alpha * 255.0f, 2.0f, 200.0f));
        DWORD col = D3DCOLOR_ARGB(a, 224, 228, 234);

        SkidVertex v0{p.pos.x - rx.x + ry.x, p.pos.y - rx.y + ry.y, p.pos.z - rx.z + ry.z, col, 0.0f, 0.0f};
        SkidVertex v1{p.pos.x + rx.x + ry.x, p.pos.y + rx.y + ry.y, p.pos.z + rx.z + ry.z, col, 1.0f, 0.0f};
        SkidVertex v2{p.pos.x - rx.x - ry.x, p.pos.y - rx.y - ry.y, p.pos.z - rx.z - ry.z, col, 0.0f, 1.0f};
        SkidVertex v3{p.pos.x + rx.x - ry.x, p.pos.y + rx.y - ry.y, p.pos.z + rx.z - ry.z, col, 1.0f, 1.0f};
        verts.push_back(v0); verts.push_back(v1); verts.push_back(v2);
        verts.push_back(v2); verts.push_back(v1); verts.push_back(v3);
    }

    if (!verts.empty()) {
        device_->DrawPrimitiveUP(D3DPT_TRIANGLELIST,
                                 static_cast<UINT>(verts.size() / 3),
                                 verts.data(), sizeof(SkidVertex));
    }

    device_->SetRenderState(D3DRS_ZWRITEENABLE, TRUE);
    device_->SetRenderState(D3DRS_ALPHABLENDENABLE, FALSE);
    device_->SetRenderState(D3DRS_LIGHTING, TRUE);
    device_->SetRenderState(D3DRS_COLORWRITEENABLE,15);
#else
    (void)particles;
#endif
}

void RenderD3D9::drawPostQuad(IDirect3DPixelShader9* ps, uint32_t w, uint32_t h,
                                float dx, float dy, float threshold) {
    const bool point = ps==finish_ps_ || (ps==down_ps_ && (!indoor_ || threshold==1 || threshold==3));
    device_->SetSamplerState(0,D3DSAMP_MINFILTER,point?D3DTEXF_POINT:D3DTEXF_LINEAR);
    device_->SetSamplerState(0,D3DSAMP_MAGFILTER,point?D3DTEXF_POINT:D3DTEXF_LINEAR);
    // D3D9 places the first pixel at (0,0). Downsampling uses the input
    // texel for the half-texel offset. Other passes use the output pixel.
    const float delta[4] = {ps==down_ps_ ? 0.f:1.f/w, ps==down_ps_ ? 0.f:1.f/h,0,0};
    const float args[4] = {dx,dy,threshold,0};
    const float inv=1.f/std::max(exposure_.total(),1.e-8f);
    const float vision[4]={exposure_.cones*inv,exposure_.scotopicScale()*inv,0,0};
    device_->SetPixelShaderConstantF(1,vision,1);
    const PostQuadUV quad[]={{0,0},{1,0},{0,1},{1,1}};
    device_->SetVertexDeclaration(post_vdecl_);
    device_->SetVertexShader(quad_vs_);
    device_->SetPixelShader(ps);
    device_->SetVertexShaderConstantF(0,delta,1);
    device_->SetPixelShaderConstantF(0,args,1);
    if(FAILED(device_->DrawPrimitiveUP(D3DPT_TRIANGLESTRIP,2,quad,sizeof(PostQuadUV)))) ++draw_errors_;
}

void RenderD3D9::postPass(IDirect3DTexture9* src,IDirect3DTexture9* dst,IDirect3DPixelShader9* ps,
                         float dx,float dy,float threshold) {
    IDirect3DSurface9* target=nullptr;
    if(!src || !dst || FAILED(dst->GetSurfaceLevel(0,&target))) { ++draw_errors_; return; }
    D3DSURFACE_DESC d{};
    target->GetDesc(&d);
    device_->SetTexture(0,nullptr);
    HRESULT hr=device_->SetRenderTarget(0,target);
    target->Release();
    if (FAILED(hr)) { ++draw_errors_; return; }
    device_->SetTexture(0,src);
    drawPostQuad(ps,d.Width,d.Height,dx,dy,threshold);
}

void RenderD3D9::measureScene(float dt, bool indoor) {
    if(!sysmem_expose_1_)return;
    IDirect3DSurface9* restore=nullptr;
    if(FAILED(device_->GetRenderTarget(0,&restore))) { ++draw_errors_; return; }
    if (!indoor) {
        IDirect3DSurface9* rt=nullptr;
        if(SUCCEEDED(rt_expose_64_->GetSurfaceLevel(0,&rt))) {
            if(SUCCEEDED(device_->SetRenderTarget(0,rt))) {
                measuring_=true;
                device_->Clear(0,nullptr,D3DCLEAR_TARGET|D3DCLEAR_ZBUFFER,0,1,0);
                const auto before=static_draws_;
                renderWorldMeshes();
                static_draws_=before;
                measuring_=false;
            } else ++draw_errors_;
            rt->Release();
        }
        device_->SetRenderState(D3DRS_ZENABLE,FALSE);
        device_->SetRenderState(D3DRS_ZWRITEENABLE,FALSE);
        device_->SetSamplerState(0,D3DSAMP_MIPFILTER,D3DTEXF_NONE);
        device_->SetSamplerState(0,D3DSAMP_ADDRESSU,D3DTADDRESS_CLAMP);
        device_->SetSamplerState(0,D3DSAMP_ADDRESSV,D3DTADDRESS_CLAMP);
    } else {
        postPass(rt_scene_,rt_meter_,down_ps_,1.f/width_,1.f/height_,3);
        postPass(rt_meter_,rt_expose_64_,down_ps_,1.f/256,1.f/256,2);
    }
    postPass(rt_expose_64_,rt_expose_16_,down_ps_,1.f/64,1.f/64,2);
    postPass(rt_expose_16_,rt_expose_4_,down_ps_,1.f/16,1.f/16,2);
    postPass(rt_expose_4_,rt_expose_1_,down_ps_,1.f/4,1.f/4,2);
    device_->SetTexture(0,nullptr);
    if(FAILED(device_->SetRenderTarget(0,restore))) ++draw_errors_;
    restore->Release();
    IDirect3DSurface9* tiny=nullptr;
    if(SUCCEEDED(rt_expose_1_->GetSurfaceLevel(0,&tiny))) {
        D3DLOCKED_RECT lr{};
        if(SUCCEEDED(device_->GetRenderTargetData(tiny,sysmem_expose_1_)) &&
           SUCCEEDED(sysmem_expose_1_->LockRect(&lr,nullptr,D3DLOCK_READONLY))) {
            if (indoor) {
                // Both metered values are non-negative binary16 light levels.
                auto light=[](uint16_t bits) {
                    const int e=(bits>>10)&31;
                    const int m=bits&1023;
                    if ((bits&0x8000) || e==31) return 0.f;
                    return std::ldexp(float(e?1024+m:m),e?e-25:-24);
                };
                const auto* v=static_cast<const uint16_t*>(lr.pBits);
                const float inv=1.f/std::max(1e-8f,exposure_.total());
                exposure_.sample(light(v[0])*inv,light(v[1])*inv,dt,true);
            } else {
                const auto* v=static_cast<const float*>(lr.pBits);
                exposure_.sample(v[0],v[1],dt,false);
            }
            sysmem_expose_1_->UnlockRect();
        } else ++draw_errors_;
        tiny->Release();
    }
    if(!indoor) {
        device_->SetSamplerState(0,D3DSAMP_MINFILTER,D3DTEXF_LINEAR);
        device_->SetSamplerState(0,D3DSAMP_MAGFILTER,D3DTEXF_LINEAR);
        device_->SetSamplerState(0,D3DSAMP_MIPFILTER,D3DTEXF_LINEAR);
        device_->SetSamplerState(0,D3DSAMP_ADDRESSU,D3DTADDRESS_WRAP);
        device_->SetSamplerState(0,D3DSAMP_ADDRESSV,D3DTADDRESS_WRAP);
        device_->SetRenderState(D3DRS_ZENABLE,TRUE);
        device_->SetRenderState(D3DRS_ZWRITEENABLE,TRUE);
        device_->SetVertexShader(nullptr);
        device_->SetPixelShader(nullptr);
        device_->Clear(0,nullptr,D3DCLEAR_ZBUFFER,0,1,0);
    }
}

void RenderD3D9::resolveHdrPostProcess(float dt) {
    if(!device_) return;
    device_->SetRenderState(D3DRS_FILLMODE,D3DFILL_SOLID);
    if (!scene_in_offscreen_rt_ || post_resolved_this_frame_) return;
    post_resolved_this_frame_=true;
    device_->SetRenderState(D3DRS_ZENABLE,FALSE);
    device_->SetRenderState(D3DRS_ZWRITEENABLE,FALSE);
    device_->SetRenderState(D3DRS_ALPHABLENDENABLE,FALSE);
    device_->SetRenderState(D3DRS_ALPHATESTENABLE,FALSE);
    for(DWORD s=0;s<6;s++) {
        device_->SetTexture(s,nullptr);
        device_->SetSamplerState(s,D3DSAMP_MIPFILTER,D3DTEXF_NONE);
        device_->SetSamplerState(s,D3DSAMP_ADDRESSU,D3DTADDRESS_CLAMP);
        device_->SetSamplerState(s,D3DSAMP_ADDRESSV,D3DTADDRESS_CLAMP);
    }
    if (indoor_ && !wireframe_) measureScene(dt,true);
    for(int i=0;i<GLOW_LEVELS;i++){
        // The garage switches to fixed-size levels after the first
        // reduction. Frunze retains the fractional size used by the
        // level generator when it computes texture increments.
        const float factor=i ? float(2<<i) : 1.f;
        const float sx=indoor_ && i ? .5f/glow_w_[i] : factor/(width_+factor-1);
        const float sy=indoor_ && i ? .5f/glow_h_[i] : factor/(height_+factor-1);
        postPass(i?rt_glow_[i-1]:rt_scene_,rt_glow_[i],down_ps_,sx,sy,i?0.f:1.f);
    }
    for(int i=0;i<GLOW_LEVELS;i++){
        // Both horizontal and vertical kernels use a step of 1/width.
        const float x=1.f/glow_w_[i], y=x;
        postPass(rt_glow_[i],rt_glow_tmp_[i],blur_ps_,x,0);
        postPass(rt_glow_tmp_[i],rt_glow_[i],blur_ps_,0,y);
    }
    device_->SetRenderTarget(0,backbuffer_surf_);
    device_->SetTexture(0,rt_scene_);
    for(int i=0;i<GLOW_LEVELS;i++) device_->SetTexture(1+i,rt_glow_[i]);
    drawPostQuad(finish_ps_,width_,height_,0,0,indoor_ ? 1.f : 0.f);
    for(DWORD i=0;i<6;i++) device_->SetTexture(i,nullptr);
    device_->SetVertexShader(nullptr);
    device_->SetPixelShader(nullptr);
    device_->SetRenderState(D3DRS_ZENABLE,TRUE);
    device_->SetRenderState(D3DRS_ZWRITEENABLE,TRUE);
    scene_in_offscreen_rt_=false;
}

void RenderD3D9::drawHudQuad(IDirect3DTexture9* tex, float cx, float cy, float w, float h,
                             float angle_rad, float pivot_u, float pivot_v, uint32_t color) {
#ifdef _WIN32
    if (!device_ || !tex) return;
    float c = std::cos(angle_rad);
    float s = std::sin(angle_rad);

    float x0 = -pivot_u * w,       x1 = (1.0f - pivot_u) * w;
    float y0 = -pivot_v * h,       y1 = (1.0f - pivot_v) * h;

    auto rot = [&](float lx, float ly, float u, float v) -> HudVertex {
        return HudVertex{
            cx + lx * c - ly * s,
            cy + lx * s + ly * c,
            0.0f, 1.0f, color, u, v
        };
    };

    HudVertex q[4] = {
        rot(x0, y0, 0.0f, 0.0f),
        rot(x1, y0, 1.0f, 0.0f),
        rot(x0, y1, 0.0f, 1.0f),
        rot(x1, y1, 1.0f, 1.0f)
    };
    device_->SetTexture(0, tex);
    device_->DrawPrimitiveUP(D3DPT_TRIANGLESTRIP, 2, q, sizeof(HudVertex));
#else
    (void)tex; (void)cx; (void)cy; (void)w; (void)h;
    (void)angle_rad; (void)pivot_u; (void)pivot_v; (void)color;
#endif
}

void RenderD3D9::drawHudRect(float x0, float y0, float x1, float y1, uint32_t color) {
#ifdef _WIN32
    if (!device_) return;
    HudVertex q[4] = {
        {x0, y0, 0.0f, 1.0f, color, 0.0f, 0.0f},
        {x1, y0, 0.0f, 1.0f, color, 1.0f, 0.0f},
        {x0, y1, 0.0f, 1.0f, color, 0.0f, 1.0f},
        {x1, y1, 0.0f, 1.0f, color, 1.0f, 1.0f},
    };
    device_->SetTexture(0, white_fallback_tex_);
    device_->DrawPrimitiveUP(D3DPT_TRIANGLESTRIP, 2, q, sizeof(HudVertex));
#else
    (void)x0; (void)y0; (void)x1; (void)y1; (void)color;
#endif
}

void RenderD3D9::drawHudDigit(char ch, float x, float y, float scale, uint32_t color) {
    uint8_t mask = 0;
    switch (ch) {
    case '0': mask = 0b1110111; break;
    case '1': mask = 0b0100100; break;
    case '2': mask = 0b1011101; break;
    case '3': mask = 0b1101101; break;
    case '4': mask = 0b0101110; break;
    case '5': mask = 0b1101011; break;
    case '6': mask = 0b1111011; break;
    case '7': mask = 0b0100101; break;
    case '8': mask = 0b1111111; break;
    case '9': mask = 0b1101111; break;
    case 'R': mask = 0b0111111; break;
    case 'N': mask = 0b0110111; break;
    case 'P': mask = 0b0011111; break;
    case '-': mask = 0b0001000; break;
    case '+': mask = 0b0001000; break;
    default: return;
    }
    float w = 10.0f * scale;
    float h = 18.0f * scale;
    float t = std::max(2.0f, 2.4f * scale);
    if (ch == '+') {
        drawHudRect(x, y + h*0.5f - t*0.5f, x + w, y + h*0.5f + t*0.5f, color);
        drawHudRect(x + w*0.5f - t*0.5f, y + h*0.2f, x + w*0.5f + t*0.5f, y + h*0.8f, color);
        return;
    }
    if (mask & (1 << 0)) drawHudRect(x,         y,             x + w, y + t,             color);
    if (mask & (1 << 1)) drawHudRect(x,         y,             x + t, y + h * 0.5f,      color);
    if (mask & (1 << 2)) drawHudRect(x + w - t, y,             x + w, y + h * 0.5f,      color);
    if (mask & (1 << 3)) drawHudRect(x,         y + h*0.5f-t*0.5f, x + w, y + h*0.5f+t*0.5f, color);
    if (mask & (1 << 4)) drawHudRect(x,         y + h * 0.5f,  x + t, y + h,             color);
    if (mask & (1 << 5)) drawHudRect(x + w - t, y + h * 0.5f,  x + w, y + h,             color);
    if (mask & (1 << 6)) drawHudRect(x,         y + h - t,     x + w, y + h,             color);
}

void RenderD3D9::drawStatistics() {
    auto* atlas=findD3DTexture("sysfont0");
    if(!atlas || !font_)return;
    device_->SetTexture(0,atlas);
    device_->SetRenderState(D3DRS_ALPHABLENDENABLE,TRUE);
    device_->SetRenderState(D3DRS_SRCBLEND,D3DBLEND_ONE);
    device_->SetRenderState(D3DRS_DESTBLEND,D3DBLEND_ONE);
    device_->SetRenderState(D3DRS_COLORWRITEENABLE,7);
    device_->SetSamplerState(0,D3DSAMP_ADDRESSU,D3DTADDRESS_WRAP);
    device_->SetSamplerState(0,D3DSAMP_ADDRESSV,D3DTADDRESS_WRAP);
    device_->SetTextureStageState(0,D3DTSS_COLOROP,D3DTOP_SELECTARG1);
    device_->SetTextureStageState(0,D3DTSS_COLORARG1,D3DTA_TEXTURE|D3DTA_COMPLEMENT);
    auto text=[&](const std::string& line,float y,float size) {
        float x=0,scale=size/font_->size;
        bool first=true;
        for(unsigned char ch:line) {
            const auto& g=font_->glyphs[ch];
            if(!first)x+=scale*g.left;
            first=false;
            if(ch!=' ' && g.width>0) {
                float x1=x+(g.x1-g.x0)*scale,y1=y+(g.y1-g.y0)*scale;
                float u=g.x0/font_->width,v=g.y0/font_->height;
                float u1=g.x1/font_->width,v1=g.y1/font_->height;
                const HudVertex quad[]={{x,y,0,1,0xffffffff,u,v},{x1,y,0,1,0xffffffff,u1,v},
                    {x1,y1,0,1,0xffffffff,u1,v1},{x,y1,0,1,0xffffffff,u,v1}};
                if(FAILED(device_->DrawPrimitiveUP(D3DPT_TRIANGLEFAN,2,quad,sizeof(HudVertex))))++draw_errors_;
            }
            x+=scale*(g.width+g.right);
        }
    };
    text("SM2: "+std::to_string(fps_),0,30);
    // This is the completed stream readout, not GPU memory usage.
    // The SDK loads all startup data synchronously before showing the HUD.
    text("100.0 %, 0.0 Mb",30,20);
    device_->SetTextureStageState(0,D3DTSS_COLOROP,D3DTOP_MODULATE);
    device_->SetTextureStageState(0,D3DTSS_COLORARG1,D3DTA_TEXTURE);
}

void RenderD3D9::renderCarHUD(float indicated_ms, float rpm, int gear, const char* gear_label,
                              int race_pos, int race_total, float opponent_gap_m) {
#ifdef _WIN32
    if (!device_) return;

    // Ensure offscreen HDR Bloom target is resolved to backbuffer before drawing 2D HUD
    if (scene_in_offscreen_rt_ && !post_resolved_this_frame_) {
        resolveHdrPostProcess(1.0f / 60.0f);
    }

    IDirect3DTexture9* tex_tacho  = findD3DTexture(dial_images_[0]);
    IDirect3DTexture9* tex_speedo = findD3DTexture(dial_images_[1]);
    IDirect3DTexture9* tex_needle = findD3DTexture(dial_images_[2]);
    IDirect3DTexture9* tex_shift0 = findD3DTexture(dial_images_[3]);
    IDirect3DTexture9* tex_shift1 = findD3DTexture(dial_images_[4]);

    device_->SetVertexShader(nullptr);
    device_->SetPixelShader(nullptr);
    device_->SetRenderState(D3DRS_ZENABLE, FALSE);
    device_->SetRenderState(D3DRS_ZWRITEENABLE, FALSE);
    device_->SetRenderState(D3DRS_LIGHTING, FALSE);
    device_->SetRenderState(D3DRS_ALPHABLENDENABLE, TRUE);
    device_->SetRenderState(D3DRS_SRCBLEND, D3DBLEND_SRCALPHA);
    device_->SetRenderState(D3DRS_DESTBLEND, D3DBLEND_INVSRCALPHA);

    device_->SetTexture(1, nullptr);
    device_->SetTextureStageState(0, D3DTSS_COLOROP, D3DTOP_MODULATE);
    device_->SetTextureStageState(0, D3DTSS_COLORARG1, D3DTA_TEXTURE);
    device_->SetTextureStageState(0, D3DTSS_COLORARG2, D3DTA_DIFFUSE);
    device_->SetTextureStageState(0, D3DTSS_ALPHAOP, D3DTOP_MODULATE);
    device_->SetTextureStageState(0, D3DTSS_ALPHAARG1, D3DTA_TEXTURE);
    device_->SetTextureStageState(0, D3DTSS_ALPHAARG2, D3DTA_DIFFUSE);
    device_->SetTextureStageState(1, D3DTSS_COLOROP, D3DTOP_DISABLE);
    device_->SetFVF(HUD_D3D_FVF);

    (void)gear_label;
    // Native 800x600, 1280x720 and 1920x1080 captures all use the same 128px dials.
    const float dial = std::min({128.f,float(width_)/3.f,float(height_)});
    const float half = dial * .5f;
    const float cy = float(height_) - half;
    const float speed_x = half;
    const float tach_x = float(width_) - half;
    const float shift_x = float(width_) - dial * 1.25f;
    auto angle = [](float value, float maximum) {
        const float u=value/maximum;
        const float degrees=(1.f-u)*-135.f+135.f*u;
        return static_cast<float>(degrees*3.141592653589793)/180.f;
    };

    device_->SetRenderState(D3DRS_ALPHATESTENABLE, FALSE);
    device_->SetSamplerState(0, D3DSAMP_ADDRESSU, D3DTADDRESS_CLAMP);
    device_->SetSamplerState(0, D3DSAMP_ADDRESSV, D3DTADDRESS_CLAMP);
    device_->SetSamplerState(0, D3DSAMP_MINFILTER, D3DTEXF_LINEAR);
    device_->SetSamplerState(0, D3DSAMP_MAGFILTER, D3DTEXF_LINEAR);
    device_->SetSamplerState(0, D3DSAMP_MIPFILTER, D3DTEXF_LINEAR);
    drawHudQuad(tex_speedo, speed_x, cy, dial, dial, 0.f, .5f, .5f, 0xFFFFFFFFu);
    drawHudQuad(tex_tacho, tach_x, cy, dial, dial, 0.f, .5f, .5f, 0xFFFFFFFFu);
    drawHudQuad(tex_needle, speed_x, cy, dial, dial, angle(indicated_ms, 50.f), .5f, .5f, 0xFFFFFFFFu);
    drawHudQuad(tex_needle, tach_x, cy, dial, dial, angle(rpm, 8000.f), .5f, .5f, 0xFFFFFFFFu);
    drawHudQuad(tex_shift0, shift_x, cy, half, dial, 0.f, .5f, .5f, 0xFFFFFFFFu);

    if (tex_shift0 && tex_shift1) {
        // The entire selector atlas is sampled. Each gear has a distinct alpha code.
        constexpr DWORD reference[]={22,46,74,105,140,176,215};
        device_->SetRenderState(D3DRS_ALPHABLENDENABLE,FALSE);
        device_->SetRenderState(D3DRS_ALPHATESTENABLE,TRUE);
        device_->SetRenderState(D3DRS_ALPHAFUNC,D3DCMP_EQUAL);
        device_->SetRenderState(D3DRS_ALPHAREF,reference[gear>=0 && gear<7 ? gear : 1]);
        drawHudQuad(tex_shift1,shift_x,cy,half,dial,0,.5f,.5f,0xFFFFFFFFu);
        device_->SetRenderState(D3DRS_ALPHATESTENABLE, FALSE);
        device_->SetRenderState(D3DRS_ALPHABLENDENABLE, TRUE);
    }

    if (indoor_)drawStatistics();

    // The duel readout is only present during an active race.
    if (race_total >= 2 && race_pos >= 1) {
        float rx = static_cast<float>(width_) - 172.0f;
        float ry = 22.0f;
        drawHudRect(rx, ry, rx + 150.0f, ry + 52.0f, 0xB8101620u);
        uint32_t pos_col = (race_pos == 1) ? 0xFF38F268u : 0xFFFF9828u;
        drawHudDigit('P', rx + 10.0f, ry + 11.0f, 1.5f, pos_col);
        drawHudDigit(char('0' + std::clamp(race_pos, 1, 9)), rx + 32.0f, ry + 11.0f, 1.5f, pos_col);

        char gbuf[16]{};
        int gap_i = std::clamp(static_cast<int>(std::round(opponent_gap_m)), -999, 999);
        std::snprintf(gbuf, sizeof(gbuf), "%+4d", gap_i);
        for (int i = 0; gbuf[i] != '\0' && i < 5; ++i) {
            drawHudDigit(gbuf[i], rx + 68.0f + i * 15.0f, ry + 16.0f, 1.05f, 0xFFE8F0FFu);
        }
    }

    device_->SetRenderState(D3DRS_ALPHABLENDENABLE, FALSE);
    device_->SetRenderState(D3DRS_ZWRITEENABLE, TRUE);
    device_->SetRenderState(D3DRS_ZENABLE, TRUE);
    device_->SetRenderState(D3DRS_LIGHTING, TRUE);
#else
    (void)indicated_ms; (void)rpm; (void)gear; (void)gear_label;
    (void)race_pos; (void)race_total; (void)opponent_gap_m;
#endif
}

void RenderD3D9::endFrame() {
#ifdef _WIN32
    if (!device_) return;
    if (scene_in_offscreen_rt_ && !post_resolved_this_frame_) {
        resolveHdrPostProcess(1.0f / 60.0f);
    }
    if (FAILED(device_->EndScene())) ++draw_errors_;
#endif
}

bool RenderD3D9::readFrame(std::vector<uint8_t>& bgra) {
    if (!device_) return false;
    IDirect3DSurface9* src=nullptr;
    if(FAILED(device_->GetBackBuffer(0,0,D3DBACKBUFFER_TYPE_MONO,&src))) return false;
    D3DSURFACE_DESC d{};
    src->GetDesc(&d);
    if(!readback_ && (d.Format==D3DFMT_X8R8G8B8 || d.Format==D3DFMT_A8R8G8B8))
        device_->CreateOffscreenPlainSurface(d.Width,d.Height,d.Format,D3DPOOL_SYSTEMMEM,&readback_,nullptr);
    bool ok=readback_ && SUCCEEDED(device_->GetRenderTargetData(src,readback_));
    src->Release();
    D3DLOCKED_RECT lr{};
    if(!ok || FAILED(readback_->LockRect(&lr,nullptr,D3DLOCK_READONLY))) return false;
    bgra.resize(size_t(d.Width)*d.Height*4);
    for(unsigned y=0;y<d.Height;y++)
        std::memcpy(bgra.data()+y*d.Width*4,static_cast<uint8_t*>(lr.pBits)+y*lr.Pitch,d.Width*4);
    readback_->UnlockRect();
    return true;
}

void RenderD3D9::present() {
#ifdef _WIN32
    if(device_ && FAILED(device_->Present(nullptr,nullptr,nullptr,nullptr))) ++draw_errors_;
#endif
}

IDirect3DTexture9* RenderD3D9::findD3DTexture(const std::string& tex_name) const {
    if (tex_name.empty()) return nullptr;
    auto it = tex_by_stem_.find(normalize_stem(tex_name));
    return (it != tex_by_stem_.end()) ? it->second : nullptr;
}

IDirect3DCubeTexture9* RenderD3D9::findD3DCubeTexture(const std::string& tex_name) const {
    if (tex_name.empty()) return nullptr;
    auto it = cube_by_stem_.find(normalize_stem(tex_name));
    return (it != cube_by_stem_.end()) ? it->second : nullptr;
}

Ptr<ResImage> RenderD3D9::createTextureFromArtTex(const std::string& name,
                                                  const std::vector<uint8_t>& data) {
    auto it = textures_.find(name);
    if (it != textures_.end()) return it->second;

    Ptr<ResImage> img(new ResImage());
    img->name = name;
    std::string stem = normalize_stem(name);

    if (ArtTexHeader::parse(data, img->header)) {
        img->pixel_data.assign(data.begin() + 32, data.end());

        if (img->header.format == ArtTexFormat::A32B32G32R32F) {
            size_t n_floats = img->pixel_data.size() / 4;
            img->hdr_floats.resize(n_floats);
            for (size_t i = 0; i < n_floats; ++i) {
                img->hdr_floats[i] = rd_f32(img->pixel_data.data() + i * 4);
            }
        }

#ifdef _WIN32
        if (device_ && img->header.width > 0 && img->header.height > 0) {
            D3DFORMAT d3dfmt = D3DFMT_UNKNOWN;
            if (img->header.format == ArtTexFormat::DXT1) d3dfmt = D3DFMT_DXT1;
            else if (img->header.format == ArtTexFormat::DXT3) d3dfmt = D3DFMT_DXT3;
            else if (img->header.format == ArtTexFormat::A8R8G8B8) d3dfmt = D3DFMT_A8R8G8B8;
            else if (img->header.format == ArtTexFormat::L16) d3dfmt = D3DFMT_L16;

            if (img->header.is_cube != 0 && img->header.face_count == 6 && d3dfmt != D3DFMT_UNKNOWN) {
                uint32_t mips = std::max(1u, img->header.mip_count);
                IDirect3DCubeTexture9* cube = nullptr;
                bool l16_fallback_a8 = false;
                HRESULT hr = device_->CreateCubeTexture(img->header.width, mips, 0, d3dfmt,
                                                        D3DPOOL_MANAGED, &cube, nullptr);
                if (FAILED(hr) && d3dfmt == D3DFMT_L16) {
                    d3dfmt = D3DFMT_A8R8G8B8;
                    l16_fallback_a8 = true;
                    hr = device_->CreateCubeTexture(img->header.width, mips, 0, d3dfmt,
                                                    D3DPOOL_MANAGED, &cube, nullptr);
                }
                if (SUCCEEDED(hr) && cube) {
                    size_t off = 0;
                    for (uint32_t face = 0; face < 6; ++face) {
                        uint32_t mw = img->header.width;
                        for (uint32_t level = 0; level < mips; ++level) {
                            size_t src_row = (img->header.format == ArtTexFormat::L16) ? (mw * 2u) : (mw * 4u);
                            size_t src_bytes = src_row * mw;
                            if (off + src_bytes > img->pixel_data.size()) break;

                            D3DLOCKED_RECT lr{};
                            if (SUCCEEDED(cube->LockRect(static_cast<D3DCUBEMAP_FACES>(face), level, &lr, nullptr, 0))) {
                                const uint8_t* src = img->pixel_data.data() + off;
                                uint8_t* dst = static_cast<uint8_t*>(lr.pBits);
                                if (l16_fallback_a8) {
                                    for (uint32_t r = 0; r < mw; ++r) {
                                        const uint16_t* s16 = reinterpret_cast<const uint16_t*>(src + r * src_row);
                                        uint8_t* d8 = dst + r * lr.Pitch;
                                        for (uint32_t c = 0; c < mw; ++c) {
                                            uint8_t v = static_cast<uint8_t>(s16[c] >> 8);
                                            d8[c * 4 + 0] = v; d8[c * 4 + 1] = v; d8[c * 4 + 2] = v; d8[c * 4 + 3] = 255;
                                        }
                                    }
                                } else {
                                    for (uint32_t r = 0; r < mw; ++r) {
                                        std::memcpy(dst + r * lr.Pitch, src + r * src_row, src_row);
                                    }
                                }
                                cube->UnlockRect(static_cast<D3DCUBEMAP_FACES>(face), level);
                            }
                            off += src_bytes;
                            mw = std::max(1u, mw / 2u);
                        }
                    }
                    img->d3d_cube = cube;
                    cube_by_stem_[stem] = cube;
                    if (stem == "envmap_rgb") cube_by_stem_["envmap"] = cube;
                }
            } else if (img->header.is_cube == 0 && d3dfmt != D3DFMT_UNKNOWN) {
                uint32_t mips = std::max(1u, img->header.mip_count);
                IDirect3DTexture9* tex = nullptr;
                bool l16_fallback_a8 = false;
                HRESULT hr = device_->CreateTexture(img->header.width, img->header.height,
                                                    mips, 0, d3dfmt, D3DPOOL_MANAGED, &tex, nullptr);
                if (FAILED(hr) && d3dfmt == D3DFMT_L16) {
                    d3dfmt = D3DFMT_A8R8G8B8;
                    l16_fallback_a8 = true;
                    hr = device_->CreateTexture(img->header.width, img->header.height,
                                                mips, 0, d3dfmt, D3DPOOL_MANAGED, &tex, nullptr);
                }
                if (SUCCEEDED(hr) && tex) {
                    size_t off = 0;
                    uint32_t mw = img->header.width;
                    uint32_t mh = img->header.height;
                    for (uint32_t level = 0; level < mips; ++level) {
                        size_t level_bytes = 0, row_bytes = 0;
                        uint32_t num_rows = 0;
                        if (d3dfmt == D3DFMT_DXT1 || d3dfmt == D3DFMT_DXT3) {
                            uint32_t bw = std::max(1u, (mw + 3u) / 4u);
                            uint32_t bh = std::max(1u, (mh + 3u) / 4u);
                            size_t blk = (d3dfmt == D3DFMT_DXT1) ? 8u : 16u;
                            row_bytes = bw * blk;
                            num_rows = bh;
                            level_bytes = row_bytes * num_rows;
                        } else if (img->header.format == ArtTexFormat::L16) {
                            row_bytes = mw * 2u;
                            num_rows = mh;
                            level_bytes = row_bytes * num_rows;
                        } else {
                            row_bytes = mw * 4u;
                            num_rows = mh;
                            level_bytes = row_bytes * num_rows;
                        }
                        if (off + level_bytes > img->pixel_data.size()) break;

                        D3DLOCKED_RECT lr{};
                        if (SUCCEEDED(tex->LockRect(level, &lr, nullptr, 0))) {
                            const uint8_t* src = img->pixel_data.data() + off;
                            uint8_t* dst = static_cast<uint8_t*>(lr.pBits);
                            if (l16_fallback_a8) {
                                for (uint32_t r = 0; r < num_rows; ++r) {
                                    const uint16_t* s16 = reinterpret_cast<const uint16_t*>(src + r * row_bytes);
                                    uint8_t* d8 = dst + r * lr.Pitch;
                                    for (uint32_t c = 0; c < mw; ++c) {
                                        uint8_t v = static_cast<uint8_t>(s16[c] >> 8);
                                        d8[c * 4 + 0] = v; d8[c * 4 + 1] = v; d8[c * 4 + 2] = v; d8[c * 4 + 3] = 255;
                                    }
                                }
                            } else {
                                for (uint32_t r = 0; r < num_rows; ++r) {
                                    std::memcpy(dst + r * lr.Pitch, src + r * row_bytes, row_bytes);
                                }
                            }
                            tex->UnlockRect(level);
                        }
                        off += level_bytes;
                        mw = std::max(1u, mw / 2u);
                        mh = std::max(1u, mh / 2u);
                    }
                    if(stem=="waves1" && mips==1 && d3dfmt==D3DFMT_A8R8G8B8 && wave_frames_.empty()) {
                        const auto w=img->header.width, h=img->header.height;
                        const size_t span=size_t(w)*h*4;
                        for(size_t frame=1;frame<img->header.face_count && (frame+1)*span<=img->pixel_data.size();frame++) {
                            IDirect3DTexture9* ft=nullptr;
                            if(FAILED(device_->CreateTexture(w,h,1,0,d3dfmt,D3DPOOL_MANAGED,&ft,nullptr))) break;
                            D3DLOCKED_RECT rec{};
                            if(FAILED(ft->LockRect(0,&rec,nullptr,0))) { ft->Release(); break; }
                            for(unsigned y=0;y<h;y++)
                                std::memcpy(static_cast<uint8_t*>(rec.pBits)+y*rec.Pitch,img->pixel_data.data()+frame*span+y*w*4,w*4);
                            ft->UnlockRect(0);
                            wave_frames_.push_back(ft);
                        }
                    }
                    img->d3d_tex = tex;
                    tex_by_stem_[stem] = tex;
                }
            }
        }
#endif
    } else {
        img->pixel_data = data;
    }

    img_by_stem_[stem] = img;
    textures_[name] = img;
    return img;
}

Ptr<ResTech> RenderD3D9::registerTechnique(const LoadedResource& res) {
    std::unordered_map<std::string, std::string> defs;
    for (size_t i = 2; i + 1 < res.params.size(); i += 2) {
        defs[res.params[i].str_val] = res.params[i + 1].str_val;
    }
    std::string sig = buildPermSignature(res.name, defs);

    // Reuse existing compiled GPU permutation if already loaded from a previous .pak!
    auto existing = unique_perms_.find(sig);
    if (existing != unique_perms_.end()) {
        techniques_.push_back(existing->second);
        return existing->second;
    }

    Ptr<ResTech> tech(new ResTech());
    tech->technique_name = res.name;
    tech->defines = std::move(defs);
    tech->perm_signature = sig;
    tech->shader_blob = res.payload;

    const uint8_t* b = tech->shader_blob.data();
    size_t blen = tech->shader_blob.size();
    for (size_t i = 4; i + 8 <= blen; ++i) {
        uint32_t tok = rd_u32(b + i);
        if ((tok == 0xFFFE0101u || tok == 0xFFFE0200u || tok == 0xFFFE0300u) && tech->vs_bytecode.empty()) {
            extractD3D9ShaderBytecode(b, blen, i, tech->vs_bytecode, tech->vs_consts);
        } else if ((tok == 0xFFFF0104u || tok == 0xFFFF0200u || tok == 0xFFFF020Au || tok == 0xFFFF0300u) &&
                   tech->ps_bytecode.empty()) {
            extractD3D9ShaderBytecode(b, blen, i, tech->ps_bytecode, tech->ps_consts);
        }
    }

    if (!tech->vs_bytecode.empty()) ++compiled_shader_programs_;
    if (!tech->ps_bytecode.empty()) ++compiled_shader_programs_;

    // The raw bytecode is retained for inspection. Drawing uses the source shaders.
    unique_perms_[sig] = tech;
    techniques_.push_back(tech);
    return tech;
}

Ptr<GpuMesh> RenderD3D9::uploadGeoMesh(const GeoMeshData& mesh, bool add_to_world,
                                       const std::string& vrtdiff_stem) {
    if (mesh.vertices.empty() || mesh.indices.empty()) return Ptr<GpuMesh>{};

    Ptr<GpuMesh> gm(new GpuMesh());
    gm->name = mesh.name;
    gm->bbox_center = mesh.bbox_center;
    gm->bbox_extents = mesh.bbox_extents;
    gm->bbox_radius = mesh.bbox_radius;
    gm->vertex_count = static_cast<uint32_t>(mesh.vertices.size());
    gm->index_count = static_cast<uint32_t>(mesh.indices.size());
    gm->batches = mesh.batches;
    // Keep the lightmaps that were loaded with this LOD, before another LOD reuses their stem.
    for(const auto& b:mesh.batches)
        gm->lightmaps.emplace_back(findD3DTexture(b.lightmap_name+"_rgb"),findD3DTexture(b.lightmap_name+"_l16"));

    const std::vector<float>* vrtdiff = nullptr;
    if (!vrtdiff_stem.empty()) {
        auto it = img_by_stem_.find(normalize_stem(vrtdiff_stem) + "_vrtdiff");
        if (it != img_by_stem_.end() && it->second->hdr_floats.size() >= mesh.vertices.size() * 4) {
            vrtdiff = &it->second->hdr_floats;
        }
    }

#ifdef _WIN32
    if (device_) {
        std::vector<GeoVertex> gpu_verts = mesh.vertices;
        if (vrtdiff) {
            // Vertex light records are [auxiliary, R, G, B]. MEGA uses a NaN
            // sentinel for the auxiliary value. Preserve unlit (zero) vertices.
            const float* f = vrtdiff->data();
            for (size_t i = 0; i < gpu_verts.size(); ++i) {
                gpu_verts[i].cr = std::max(0.f,f[i*4+1]);
                gpu_verts[i].cg = std::max(0.f,f[i*4+2]);
                gpu_verts[i].cb = std::max(0.f,f[i*4+3]);
                gpu_verts[i].ca = 1.0f;
            }
        } else {
            // Default outdoor HDR irradiance from scene sun + sky ambient
            for (auto& gv : gpu_verts) {
                float ndotl = std::max(0.0f, -(gv.nx * sun_dir_.x + gv.ny * sun_dir_.y + gv.nz * sun_dir_.z));
                gv.cr = ambient_hdr_.x + direct_hdr_.x * ndotl * 0.55f;
                gv.cg = ambient_hdr_.y + direct_hdr_.y * ndotl * 0.55f;
                gv.cb = ambient_hdr_.z + direct_hdr_.z * ndotl * 0.55f;
                gv.ca = 1.0f;
            }
        }

        for (const auto& bat : mesh.batches) {
            if (bat.opacity < 0.95f) {
                for (uint32_t t = 0; t < bat.tri_count * 3; ++t) {
                    uint32_t vi = mesh.indices[bat.index_start + t];
                    if (vi < gpu_verts.size()) gpu_verts[vi].ca = bat.opacity;
                }
            }
        }

        UINT vb_bytes = static_cast<UINT>(gpu_verts.size() * sizeof(GeoVertex));
        if (SUCCEEDED(device_->CreateVertexBuffer(vb_bytes, 0, 0,
                                                  D3DPOOL_MANAGED, &gm->vb, nullptr))) {
            void* dst = nullptr;
            if (SUCCEEDED(gm->vb->Lock(0, vb_bytes, &dst, 0))) {
                std::memcpy(dst, gpu_verts.data(), vb_bytes);
                gm->vb->Unlock();
            }
        }

        UINT ib_bytes = static_cast<UINT>(mesh.indices.size() * sizeof(uint32_t));
        if (SUCCEEDED(device_->CreateIndexBuffer(ib_bytes, 0, D3DFMT_INDEX32,
                                                 D3DPOOL_MANAGED, &gm->ib, nullptr))) {
            void* dst = nullptr;
            if (SUCCEEDED(gm->ib->Lock(0, ib_bytes, &dst, 0))) {
                std::memcpy(dst, mesh.indices.data(), ib_bytes);
                gm->ib->Unlock();
            }
        }
    }
#endif

    if (add_to_world) {
        addWorldInstance(gm, Mat4{}, true);
    }
    return gm;
}

} // namespace artyshock
