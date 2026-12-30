#pragma once

#include "../core/Types.hpp"
#include "../core/PakLoader.hpp"
#include "SceneGraph.hpp"
#include "EyeAdaptation.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

struct IDirect3D9;
struct IDirect3DDevice9;
struct IDirect3DSurface9;
struct IDirect3DBaseTexture9;
struct IDirect3DTexture9;
struct IDirect3DCubeTexture9;
struct IDirect3DVertexBuffer9;
struct IDirect3DIndexBuffer9;
struct IDirect3DVertexShader9;
struct IDirect3DPixelShader9;
struct IDirect3DVertexDeclaration9;

namespace artyshock {

enum class ArtTexFormat : uint32_t {
    Unknown        = 0,
    A8R8G8B8       = 3,
    DXT1           = 4,
    DXT3           = 5,  // ART type 5 has explicit 4-bit alpha (FourCC 0x33545844).
    A32B32G32R32F  = 7,
    L16            = 10,
};

struct ArtTexHeader {
    char magic[4]{};
    uint32_t flags = 0;
    uint32_t is_cube = 0;
    uint32_t width = 0;
    uint32_t height = 0;
    ArtTexFormat format = ArtTexFormat::Unknown;
    uint32_t mip_count = 1;
    uint32_t face_count = 1;

    static bool parse(const std::vector<uint8_t>& bytes, ArtTexHeader& out);
};

class ResImage : public RefCounted {
public:
    ~ResImage() override;
    std::string name;
    ArtTexHeader header;
    std::vector<uint8_t> pixel_data;
    std::vector<float> hdr_floats; // Populated for A32B32G32R32F (*_vrtdiff)
    IDirect3DTexture9* d3d_tex = nullptr;
    IDirect3DCubeTexture9* d3d_cube = nullptr;
};

// Single-page bitmap font stored as a type 4 resource in MEGA startup.pak.
// Offsets are measured in pixels at the design size, including half texels.
class ResFont final : public RefCounted {
public:
    struct Glyph {
        float left=0, width=0, right=0;
        float x0=0, y0=0, x1=0, y1=0;
    };
    float size=0, width=0, height=0;
    std::array<Glyph,256> glyphs{};
    bool load(const std::vector<uint8_t>& bytes);
};

struct ShaderConstDesc {
    std::string name;
    uint16_t reg_set = 0; // 2=float4, 3=sampler
    uint16_t reg_index = 0;
    uint16_t reg_count = 1;
};

class ResTech : public RefCounted {
public:
    ~ResTech() override;
    std::string technique_name;
    std::string perm_signature;
    std::unordered_map<std::string, std::string> defines;
    std::vector<uint8_t> shader_blob;
    std::vector<uint32_t> vs_bytecode;
    std::vector<uint32_t> ps_bytecode;
    std::vector<ShaderConstDesc> vs_consts;
    std::vector<ShaderConstDesc> ps_consts;
    IDirect3DVertexShader9* vs = nullptr;
    IDirect3DPixelShader9* ps = nullptr;

    std::string getDefine(const std::string& k) const {
        auto it = defines.find(k);
        return (it != defines.end()) ? it->second : "";
    }
};

/// Decoded D3D9 state object entry from tmp\bin\PC\tech.bin (0x004afe90 / 0x0059bd28).
struct TechBinStateCmd {
    uint32_t cmd = 0;      // 1..11 (Sampler, SetTex, VSNull, PSNull, RS, TSS, VDecl, VS, VSConst, PS, PSConst)
    int32_t state_id = -1;
    uint32_t arg0 = 0;
    uint32_t arg1 = 0;
    uint32_t arg2 = 0;
    std::vector<float> float_data;
};

struct GpuMesh : public RefCounted {
    ~GpuMesh() override;
    bool receives_sun_shadow=true;
    std::string name;
    Vec3 bbox_center{}, bbox_extents{};
    float bbox_radius = 0.0f;
    uint32_t vertex_count = 0;
    uint32_t index_count = 0;
    IDirect3DVertexBuffer9* vb = nullptr;
    IDirect3DIndexBuffer9* ib = nullptr;
    std::vector<GeoSubmeshBatch> batches;
    std::vector<std::pair<IDirect3DTexture9*,IDirect3DTexture9*>> lightmaps;
};

struct WorldMeshInstance {
    Ptr<GpuMesh> mesh;
    Mat4 world_mat;
    bool has_identity_mat = true;
};

struct SkidQuad {
    Vec3 p0, p1, p2, p3;
    float previous_alpha,alpha;
    float previous_v,v;
};

struct SmokeParticleSprite {
    Vec3 pos{};
    float radius = 0.35f;
    float alpha = 0.5f;
    float angle = 0.0f;
};

struct TrafficLightLampVisual {
    Vec3 pos{};
    uint32_t argb_color = 0xFFFF2020u; // Bright emissive red/yellow/green
    float radius = 0.28f;
};

/// Direct3D 9 renderer for the two archive formats.
class RenderD3D9 {
    friend class DriveArchive;
public:
    ~RenderD3D9();

    bool initialize(void* hwnd, uint32_t width, uint32_t height, bool fullscreen, bool indoor=false);
    void shutdown();

    void registerFont(const LoadedResource& res);
    const ResFont* systemFont() const { return font_.get(); }
    bool loadTechBin(const std::vector<uint8_t>& tech_bin_bytes);

    const Vec3& viewEye() const { return cam_eye_; }
    const Vec3& viewDirection() const { return cam_forward_; }
    void setCameraAxes(const Vec3& eye, const Vec3& forward, const Vec3& up, float fov_x_rad,
                       float z_near, float z_far);
    void setSceneLighting(const Vec3& ambient_hdr, const Vec3& direct_hdr, const Vec3& sun_dir);
    void setSkyMesh(const Ptr<GpuMesh>& sky_mesh, float scale = 2000.0f);
    void setWaterMesh(const Ptr<GpuMesh>& water_mesh, const Mat4& water_mat);

    struct PointLight {
        Vec3 position, color, attenuation;
    };
    void addPointLight(const PointLight& light) { point_lights_.push_back(light); }
    size_t pointLightCount() const { return point_lights_.size(); }
    void setPlayerMesh(const Mat4& world) {
        probe_origin_={world.m[12],world.m[13],world.m[14]};
    }
    void clearWorldInstances();
    void addWorldInstance(const Ptr<GpuMesh>& mesh, const Mat4& world_mat, bool is_identity);

    void addSkidSegment(int wheel,const SkidQuad& q);
    void configureTrace(std::string material,float width,float start) {
        // Both demos store "wrtace" as the material key. Its texture
        // is the "im/wtrace" entry in the context pack.
        trace_image_=material=="wrtace"?"wtrace":std::move(material);
        trace_width_=width;
        trace_start_=start;
    }
    void configureDials(const std::array<std::string,5>& images) { dial_images_=images; }
    void ageSkidMarks();
    void clearSkidMarks() { traces_={}; }
    size_t skidCount(size_t wheel) const { return traces_.at(wheel).segments.size(); }

    bool beginFrame(float elapsed_sec = 0.0f, float dt = 1.0f / 60.0f, bool startup = false);
    void renderSkybox();
    bool beginCarShadow(const Vec3& center,float radius);
    void addShadowCaster(const GpuMesh* mesh, const Mat4& world);
    void endCarShadow();
    void renderWorldMeshes();
    void renderWater(float elapsed_sec);
    void renderSkidMarks();
    void renderDynamicMesh(const GpuMesh* mesh, const Mat4& world_mat,const BodyDamage* damage=nullptr);
    void renderTrafficLights(const std::vector<TrafficLightLampVisual>& lamps);
    void renderSmokeParticles(const std::vector<SmokeParticleSprite>& particles);
    void resolveHdrPostProcess(float dt);
    void renderCarHUD(float indicated_ms, float rpm, int gear, const char* gear_label,
                      int race_pos = 0, int race_total = 0, float opponent_gap_m = 0.0f);
    void endFrame();

    Ptr<ResImage> createTextureFromArtTex(const std::string& name, const std::vector<uint8_t>& data);
    Ptr<ResTech> registerTechnique(const LoadedResource& res);
    Ptr<GpuMesh> uploadGeoMesh(const GeoMeshData& mesh, bool add_to_world,
                               const std::string& vrtdiff_stem = "");

    void setPlayer(const Vec3& p,float heading,bool brake,bool reverse,int turnLamp) {
        player_pos_=p; player_yaw_=heading;
        brake_=brake; reverse_=reverse; turn_lamp_=turnLamp;
    }
    void toggleWireframe() { wireframe_=!wireframe_; }
    void toggleLights() { lights_=!lights_; }
    void indicator(float side) { signal_=(signal_==side?0:side); }
    uint32_t errors() const { return draw_errors_; }
    uint32_t movingDraws() const { return moving_draws_; }
    uint32_t staticDraws() const { return static_draws_; }
    bool readFrame(std::vector<uint8_t>& bgra);
    uint32_t width() const { return width_; }
    uint32_t height() const { return height_; }
    void present();
    IDirect3DTexture9* findD3DTexture(const std::string& tex_name) const;
    IDirect3DCubeTexture9* findD3DCubeTexture(const std::string& tex_name) const;

    size_t textureCount() const { return textures_.size(); }
    size_t techniqueCount() const { return techniques_.size(); }
    size_t uniquePermutationCount() const { return unique_perms_.size(); }
    size_t techBinStateCount() const { return tech_bin_states_.size(); }
    size_t compiledShaderCount() const { return compiled_shader_programs_; }
    size_t worldMeshCount() const { return world_instances_.size(); }
    float currentHdrExposure() const { return exposure_.total(); }
    const EyeAdaptation& adaptation() const { return exposure_; }
    bool hasDevice() const { return device_ != nullptr; }

private:
    void initPostProcessTargets();
    void releasePostProcessTargets();
    void initSmokeTexture();
    bool initShaders();
    void drawPostQuad(IDirect3DPixelShader9*,uint32_t,uint32_t,float,float,float);
    void drawGpuMesh(const GpuMesh&,const Mat4&,bool,bool,const BodyDamage* damage=nullptr);
    void drawSurface(const GpuMesh&,const GeoSubmeshBatch&,const Mat4&,bool,bool);
    IDirect3DVertexShader9 *scene_vs_=nullptr,*quad_vs_=nullptr;
    IDirect3DPixelShader9 *scene_ps_=nullptr,*sky_ps_=nullptr,*down_ps_=nullptr,*blur_ps_=nullptr,*finish_ps_=nullptr;
    void refreshReflection();
    void refreshWaterReflection();
    IDirect3DTexture9* water_reflection_=nullptr;
    Mat4 reflection_vp_;
    bool capturing_water_=false;
    int water_age_=0;
    IDirect3DCubeTexture9* reflection_ = nullptr;
    IDirect3DTexture9 *shadow_mask_ = nullptr, *shadow_temp_ = nullptr;
    IDirect3DSurface9 *shadow_depth_=nullptr, *saved_depth_=nullptr;
    IDirect3DPixelShader9* shadow_filter_=nullptr;
    Mat4 shadow_vp_;
    IDirect3DSurface9* shadow_restore_ = nullptr;
    IDirect3DPixelShader9* shadow_ps_ = nullptr;
    bool shadow_ready_ = false;
    void updatePointLights(const Mat4& world,Vec3 center);
    Vec3 probe_origin_{};
    bool lamps_loaded_=false;
    std::vector<PointLight> point_lights_;
    std::array<PointLight,4> active_lights_{};
    int reflection_face_=0;
    bool capturing_cube_ = false, have_cube_ = false;
    IDirect3DSurface9* readback_=nullptr;
    uint32_t draw_errors_=0, moving_draws_=0, static_draws_=0;
    Vec3 player_pos_{};
    bool lights_=false,wireframe_=false,brake_=false,reverse_=false;
    int turn_lamp_=0;
    float player_yaw_=0,signal_=0;
    std::vector<IDirect3DTexture9*> wave_frames_;
    Ptr<ResFont> font_;
    float fps_elapsed_=0;
    unsigned fps_=1,fps_counter_=0;
    void drawStatistics();
    void drawHudQuad(IDirect3DTexture9* tex, float cx, float cy, float w, float h,
                     float angle_rad, float pivot_u, float pivot_v, uint32_t color);
    void drawHudRect(float x0, float y0, float x1, float y1, uint32_t color);
    void drawHudDigit(char ch, float x, float y, float scale, uint32_t color);

    void* hwnd_ = nullptr;
    uint32_t width_ = 1280;
    uint32_t height_ = 720;
    bool fullscreen_ = false;
    bool indoor_=false;
    float frame_time_sec_ = 0.0f;

    IDirect3D9* d3d9_ = nullptr;
    IDirect3DDevice9* device_ = nullptr;
    IDirect3DTexture9* white_fallback_tex_ = nullptr;
    IDirect3DTexture9* neutral_detail_tex_ = nullptr;
    IDirect3DTexture9* smoke_tex_ = nullptr;
    IDirect3DVertexDeclaration9* geo_vdecl_ = nullptr;
    IDirect3DVertexDeclaration9* post_vdecl_ = nullptr;

    // Offscreen HDR + 5-octave Glow pyramid + Auto-Exposure render targets
    static constexpr int GLOW_LEVELS = 5;
    IDirect3DSurface9* backbuffer_surf_ = nullptr;
    IDirect3DTexture9* rt_scene_ = nullptr;
    std::array<IDirect3DTexture9*, GLOW_LEVELS> rt_glow_{};
    std::array<IDirect3DTexture9*, GLOW_LEVELS> rt_glow_tmp_{};
    std::array<uint32_t, GLOW_LEVELS> glow_w_{};
    std::array<uint32_t, GLOW_LEVELS> glow_h_{};
    void measureScene(float dt, bool indoor);
    void postPass(IDirect3DTexture9* src, IDirect3DTexture9* dst, IDirect3DPixelShader9* ps,
                  float dx,float dy,float threshold=0.f);
    IDirect3DTexture9* rt_meter_ = nullptr;
    IDirect3DTexture9* rt_expose_64_ = nullptr;
    IDirect3DTexture9* rt_expose_16_ = nullptr;
    IDirect3DTexture9* rt_expose_4_ = nullptr;
    IDirect3DTexture9* rt_expose_1_ = nullptr;
    IDirect3DSurface9* sysmem_expose_1_ = nullptr;
    bool scene_in_offscreen_rt_ = false;
    bool post_resolved_this_frame_ = false;
    bool measuring_ = false;

    Vec3 cam_eye_{0.0f, 15.0f, -10.0f};
    Vec3 cam_forward_{0,0,1};
    Vec3 cam_up_{0.0f, 1.0f, 0.0f};
    float cam_fov_x_rad_ = 1.2f;
    float cam_near_=.30f, cam_far_=6000.f;

    Vec3 sun_dir_{-0.45f, -0.78f, 0.42f};
    Vec3 ambient_hdr_{127.4f, 136.9f, 171.4f};
    Vec3 direct_hdr_{467.8f, 466.7f, 301.6f};
    EyeAdaptation exposure_{};

    Ptr<GpuMesh> sky_mesh_;
    float sky_scale_ = 2000.0f;
    Ptr<ResTech> skybox_tech_;
    Ptr<ResTech> water_tech_;
    Ptr<ResTech> tech_avg_expose_;
    Ptr<ResTech> tech_glow_avg4x4_;
    Ptr<ResTech> tech_glow_avg2x2_;
    Ptr<ResTech> tech_glow_blur_;
    Ptr<ResTech> tech_glow_scr_;

    Ptr<GpuMesh> water_mesh_;
    Mat4 water_mat_;

    std::unordered_map<std::string, Ptr<ResImage>> textures_;
    std::unordered_map<std::string, Ptr<ResImage>> img_by_stem_;
    std::unordered_map<std::string, IDirect3DTexture9*> tex_by_stem_;
    std::unordered_map<std::string, IDirect3DCubeTexture9*> cube_by_stem_;

    std::vector<TechBinStateCmd> tech_bin_states_;
    std::vector<Ptr<ResTech>> techniques_;
    std::unordered_map<std::string, Ptr<ResTech>> unique_perms_;
    size_t compiled_shader_programs_ = 0;

    std::vector<WorldMeshInstance> world_instances_;

    struct TireTrail {
        std::vector<SkidQuad> segments, fading;
    };
    std::array<std::string,5> dial_images_{"tacho","speedo","needle","shift0","shift1"};
    std::string trace_image_="wtrace";
    float trace_width_=.25f,trace_start_=0;
    std::array<TireTrail,4> traces_;
};

} // namespace artyshock
