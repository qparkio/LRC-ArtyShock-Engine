#include "inflate.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

uint32_t rd_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

float rd_f32(const uint8_t* p) {
    uint32_t u = rd_u32(p);
    float f = 0.0f;
    std::memcpy(&f, &u, sizeof(f));
    return f;
}

void wr_u32(std::vector<uint8_t>& buf, uint32_t v) {
    buf.push_back(static_cast<uint8_t>(v & 0xFF));
    buf.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
    buf.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
    buf.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
}

void wr_u16(std::vector<uint8_t>& buf, uint16_t v) {
    buf.push_back(static_cast<uint8_t>(v & 0xFF));
    buf.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
}

struct ParamVal {
    uint8_t tag = 0;
    uint32_t u32 = 0;
    float f32 = 0.0f;
    std::string str;
    std::array<float, 16> floats{};
};

bool read_param(const uint8_t* buf, size_t len, size_t& pos, ParamVal& out) {
    if (pos >= len) return false;
    out.tag = buf[pos++];
    switch (out.tag) {
    case 1:
        if (pos + 1 > len) return false;
        out.u32 = buf[pos++];
        return true;
    case 2:
        if (pos + 4 > len) return false;
        out.u32 = rd_u32(buf + pos);
        pos += 4;
        return true;
    case 3:
        if (pos + 4 > len) return false;
        out.f32 = rd_f32(buf + pos);
        pos += 4;
        return true;
    case 4:
    case 5: {
        if (pos >= len) return false;
        uint8_t slen = buf[pos++];
        if (pos + slen > len) return false;
        out.str.assign(reinterpret_cast<const char*>(buf + pos), slen);
        pos += slen;
        return true;
    }
    case 7:
        if (pos + 64 > len) return false;
        for (int i = 0; i < 16; ++i) out.floats[i] = rd_f32(buf + pos + i * 4);
        pos += 64;
        return true;
    case 8:
        if (pos + 12 > len) return false;
        for (int i = 0; i < 3; ++i) out.floats[i] = rd_f32(buf + pos + i * 4);
        pos += 12;
        return true;
    case 9:
        if (pos + 16 > len) return false;
        for (int i = 0; i < 4; ++i) out.floats[i] = rd_f32(buf + pos + i * 4);
        pos += 16;
        return true;
    default:
        return false;
    }
}

std::string sanitize_rel_path(const std::string& raw) {
    std::string norm = raw;
    std::replace(norm.begin(), norm.end(), '\\', '/');
    std::vector<std::string> parts;
    std::stringstream ss(norm);
    std::string item;
    while (std::getline(ss, item, '/')) {
        if (item.empty() || item == "." || item == "..") continue;
        for (char& c : item) {
            if (c == ':' || c == '*' || c == '?' || c == '"' || c == '<' || c == '>' || c == '|')
                c = '_';
        }
        parts.push_back(item);
    }
    std::string res;
    for (size_t i = 0; i < parts.size(); ++i) {
        if (i > 0) res += '/';
        res += parts[i];
    }
    return res.empty() ? "unnamed" : res;
}

bool write_file_bytes(const fs::path& p, const uint8_t* data, size_t len) {
    std::error_code ec;
    fs::create_directories(p.parent_path(), ec);
    std::ofstream ofs(p, std::ios::binary);
    if (!ofs) return false;
    if (len > 0) ofs.write(reinterpret_cast<const char*>(data), static_cast<std::streamsize>(len));
    return static_cast<bool>(ofs);
}

bool write_dds_from_arttex(const fs::path& out_dds, const uint8_t* data, size_t len) {
    if (len < 32 || std::memcmp(data, "2.11", 4) != 0) return false;
    uint32_t is_cube = rd_u32(data + 8);
    uint32_t width = rd_u32(data + 12);
    uint32_t height = rd_u32(data + 16);
    uint32_t fmt = rd_u32(data + 20);
    uint32_t mips = rd_u32(data + 24);
    uint32_t faces = rd_u32(data + 28);
    if (width == 0 || height == 0) return false;

    std::vector<uint8_t> dds;
    dds.reserve(128 + (len - 32));
    // Magic "DDS "
    dds.push_back('D'); dds.push_back('D'); dds.push_back('S'); dds.push_back(' ');

    // DDS_HEADER (124 bytes)
    wr_u32(dds, 124); // dwSize
    uint32_t flags = 0x1 | 0x2 | 0x4 | 0x1000; // CAPS | HEIGHT | WIDTH | PIXELFORMAT
    if (mips > 1) flags |= 0x20000; // MIPMAPCOUNT
    uint32_t pitch_or_lin = 0;
    if (fmt == 4) {
        flags |= 0x80000; // LINEARSIZE
        pitch_or_lin = std::max(1u, (width + 3) / 4) * std::max(1u, (height + 3) / 4) * 8;
    } else if (fmt == 5) {
        flags |= 0x80000;
        pitch_or_lin = std::max(1u, (width + 3) / 4) * std::max(1u, (height + 3) / 4) * 16;
    } else if (fmt == 3) {
        flags |= 0x8; // PITCH
        pitch_or_lin = width * 4;
    } else if (fmt == 7) {
        flags |= 0x8;
        pitch_or_lin = width * 16;
    } else if (fmt == 10) {
        flags |= 0x8;
        pitch_or_lin = width * 2;
    }
    wr_u32(dds, flags);
    wr_u32(dds, height);
    wr_u32(dds, width);
    wr_u32(dds, pitch_or_lin);
    wr_u32(dds, 0); // dwDepth
    wr_u32(dds, mips);
    for (int i = 0; i < 11; ++i) wr_u32(dds, 0); // dwReserved1[11]

    // DDS_PIXELFORMAT (32 bytes)
    wr_u32(dds, 32);
    if (fmt == 4) { // DXT1
        wr_u32(dds, 0x4); // DDPF_FOURCC
        dds.push_back('D'); dds.push_back('X'); dds.push_back('T'); dds.push_back('1');
        wr_u32(dds, 0); wr_u32(dds, 0); wr_u32(dds, 0); wr_u32(dds, 0); wr_u32(dds, 0);
    } else if (fmt == 5) { // DXT3
        wr_u32(dds, 0x4);
        dds.push_back('D'); dds.push_back('X'); dds.push_back('T'); dds.push_back('3');
        wr_u32(dds, 0); wr_u32(dds, 0); wr_u32(dds, 0); wr_u32(dds, 0); wr_u32(dds, 0);
    } else if (fmt == 3) { // A8R8G8B8
        wr_u32(dds, 0x41); // DDPF_RGB | DDPF_ALPHAPIXELS
        wr_u32(dds, 0);
        wr_u32(dds, 32);
        wr_u32(dds, 0x00FF0000u);
        wr_u32(dds, 0x0000FF00u);
        wr_u32(dds, 0x000000FFu);
        wr_u32(dds, 0xFF000000u);
    } else if (fmt == 7) { // D3DFMT_A32B32G32R32F (116)
        wr_u32(dds, 0x4);
        wr_u32(dds, 116);
        wr_u32(dds, 0); wr_u32(dds, 0); wr_u32(dds, 0); wr_u32(dds, 0); wr_u32(dds, 0);
    } else if (fmt == 10) { // L16
        wr_u32(dds, 0x20000); // DDPF_LUMINANCE
        wr_u32(dds, 0);
        wr_u32(dds, 16);
        wr_u32(dds, 0xFFFFu);
        wr_u32(dds, 0); wr_u32(dds, 0); wr_u32(dds, 0);
    } else {
        return false;
    }

    uint32_t caps = 0x1000; // DDSCAPS_TEXTURE
    uint32_t caps2 = 0;
    if (mips > 1) caps |= 0x400000 | 0x8; // MIPMAP | COMPLEX
    if (is_cube || faces == 6) {
        caps |= 0x8;
        caps2 |= 0xFE00u; // CUBEMAP + all 6 faces
    }
    wr_u32(dds, caps);
    wr_u32(dds, caps2);
    wr_u32(dds, 0); wr_u32(dds, 0); wr_u32(dds, 0);

    dds.insert(dds.end(), data + 32, data + len);
    return write_file_bytes(out_dds, dds.data(), dds.size());
}

bool write_wav_pcm(const fs::path& out_wav, uint32_t sample_rate, uint16_t bits_per_sample,
                   uint16_t channels, const uint8_t* pcm, size_t pcm_len) {
    std::vector<uint8_t> wav;
    wav.reserve(44 + pcm_len);
    uint32_t byte_rate = sample_rate * channels * (bits_per_sample / 8);
    uint16_t block_align = static_cast<uint16_t>(channels * (bits_per_sample / 8));
    wav.insert(wav.end(), {'R', 'I', 'F', 'F'});
    wr_u32(wav, static_cast<uint32_t>(36 + pcm_len));
    wav.insert(wav.end(), {'W', 'A', 'V', 'E'});
    wav.insert(wav.end(), {'f', 'm', 't', ' '});
    wr_u32(wav, 16);
    wr_u16(wav, 1); // PCM
    wr_u16(wav, channels);
    wr_u32(wav, sample_rate);
    wr_u32(wav, byte_rate);
    wr_u16(wav, block_align);
    wr_u16(wav, bits_per_sample);
    wav.insert(wav.end(), {'d', 'a', 't', 'a'});
    wr_u32(wav, static_cast<uint32_t>(pcm_len));
    wav.insert(wav.end(), pcm, pcm + pcm_len);
    return write_file_bytes(out_wav, wav.data(), wav.size());
}

bool write_obj_from_geo212(const fs::path& out_obj, const std::string& mesh_name,
                           const uint8_t* buf, size_t len) {
    if (!buf || len < 72 || std::memcmp(buf + 0x38, "21.2", 4) != 0) return false;
    uint32_t n_str  = rd_u32(buf + 0x00);
    uint32_t n_mat  = rd_u32(buf + 0x04);
    uint32_t n_obj  = rd_u32(buf + 0x08);
    uint32_t n_sub  = rd_u32(buf + 0x0C);
    uint32_t n_tri  = rd_u32(buf + 0x10);
    uint32_t n_vrt  = rd_u32(buf + 0x14);
    uint32_t n_vb   = rd_u32(buf + 0x18);
    uint32_t str_sz = rd_u32(buf + 0x44);

    size_t pos = 72;
    if (pos + str_sz + size_t(n_str) * 4 > len) return false;
    const uint8_t* sblob = buf + pos; pos += str_sz;
    const uint8_t* soffs = buf + pos; pos += size_t(n_str) * 4;

    auto get_str = [&](uint32_t idx) -> std::string {
        if (idx >= n_str) return "";
        uint32_t off = rd_u32(soffs + idx * 4);
        if (off >= str_sz) return "";
        const char* s = reinterpret_cast<const char*>(sblob + off);
        size_t l = 0, mx = str_sz - off;
        while (l < mx && s[l] != '\0') ++l;
        return std::string(s, l);
    };

    size_t need = size_t(n_mat) * 12 + size_t(n_obj) * 220 + size_t(n_sub) * 60 +
                  size_t(n_tri) * 9 + size_t(n_vb) * 28 + size_t(n_vrt) * 12;
    if (pos + need > len) return false;

    const uint8_t* mats_p = buf + pos; pos += size_t(n_mat) * 12;
    const uint8_t* objs_p = buf + pos; pos += size_t(n_obj) * 220;
    const uint8_t* subs_p = buf + pos; pos += size_t(n_sub) * 60;
    const uint8_t* tris_p = buf + pos; pos += size_t(n_tri) * 9;
    const uint8_t* vbs_p  = buf + pos; pos += size_t(n_vb)  * 28;
    const uint8_t* vrts_p = buf + pos; pos += size_t(n_vrt) * 12;

    struct VAttr { float nx = 0, ny = 1, nz = 0, u = 0, v = 0; };
    std::vector<VAttr> attrs(n_vrt);
    for (uint32_t vb = 0; vb < n_vb; ++vb) {
        const uint8_t* vd = vbs_p + vb * 28;
        uint32_t vc = rd_u32(vd + 4), vst = rd_u32(vd + 8), vby = rd_u32(vd + 12), vs = rd_u32(vd + 16);
        if (pos + vby > len) break;
        const uint8_t* ex = buf + pos; pos += vby;
        if (vst >= 12) {
            for (uint32_t i = 0; i < vc && (vs + i) < n_vrt && (i + 1) * vst <= vby; ++i) {
                const uint8_t* e = ex + i * vst;
                attrs[vs + i].nx = rd_f32(e + 0);
                attrs[vs + i].ny = rd_f32(e + 4);
                attrs[vs + i].nz = rd_f32(e + 8);
                if (vst >= 20) {
                    attrs[vs + i].u = rd_f32(e + 12);
                    attrs[vs + i].v = rd_f32(e + 16);
                }
            }
        }
    }

    std::error_code ec;
    fs::create_directories(out_obj.parent_path(), ec);
    std::ofstream ofs(out_obj);
    if (!ofs) return false;
    ofs << "# ArtyShock 21.2 Mesh: " << mesh_name << "\n";
    for (uint32_t v = 0; v < n_vrt; ++v) {
        ofs << "v " << rd_f32(vrts_p + v * 12 + 0) << " "
                    << rd_f32(vrts_p + v * 12 + 4) << " "
                    << rd_f32(vrts_p + v * 12 + 8) << "\n";
    }
    for (uint32_t v = 0; v < n_vrt; ++v) {
        ofs << "vn " << attrs[v].nx << " " << attrs[v].ny << " " << attrs[v].nz << "\n";
    }
    for (uint32_t v = 0; v < n_vrt; ++v) {
        ofs << "vt " << attrs[v].u << " " << (1.0f - attrs[v].v) << "\n";
    }
    for (uint32_t s = 0; s < n_sub; ++s) {
        const uint8_t* sp = subs_p + s * 60;
        uint32_t obj_idx = rd_u32(sp + 20), tc = rd_u32(sp + 32), ts = rd_u32(sp + 36);
        if (tc == 0 || ts + tc > n_tri) continue;
        std::string tex;
        if (obj_idx < n_obj) {
            int32_t m0 = static_cast<int32_t>(rd_u32(objs_p + size_t(obj_idx) * 220 + 0x50));
            if (m0 >= 0 && static_cast<uint32_t>(m0) < n_mat)
                tex = get_str(rd_u32(mats_p + size_t(m0) * 12));
        }
        ofs << "g submesh_" << s << (tex.empty() ? "" : ("_" + tex)) << "\n";
        if (!tex.empty()) ofs << "usemtl " << tex << "\n";
        for (uint32_t t = 0; t < tc; ++t) {
            const uint8_t* tp = tris_p + size_t(ts + t) * 9;
            uint32_t i0 = (uint32_t(tp[0]) | (uint32_t(tp[1]) << 8) | (uint32_t(tp[2]) << 16)) + 1;
            uint32_t i1 = (uint32_t(tp[3]) | (uint32_t(tp[4]) << 8) | (uint32_t(tp[5]) << 16)) + 1;
            uint32_t i2 = (uint32_t(tp[6]) | (uint32_t(tp[7]) << 8) | (uint32_t(tp[8]) << 16)) + 1;
            if (i0 <= n_vrt && i1 <= n_vrt && i2 <= n_vrt) {
                ofs << "f " << i0 << "/" << i0 << "/" << i0 << " "
                            << i1 << "/" << i1 << "/" << i1 << " "
                            << i2 << "/" << i2 << "/" << i2 << "\n";
            }
        }
    }
    return true;
}

bool decompress_pak_container(const fs::path& pak_path, std::vector<uint8_t>& raw,
                              uint32_t& out_flags, size_t& out_chunks, std::string& err) {
    std::ifstream ifs(pak_path, std::ios::binary | std::ios::ate);
    if (!ifs) { err = "Failed to open file"; return false; }
    size_t fsize = static_cast<size_t>(ifs.tellg());
    if (fsize < 8) { err = "File smaller than 8-byte header"; return false; }
    ifs.seekg(0);
    std::vector<uint8_t> comp(fsize);
    if (!ifs.read(reinterpret_cast<char*>(comp.data()), static_cast<std::streamsize>(fsize))) {
        err = "Failed to read file";
        return false;
    }

    uint32_t uncomp_size = rd_u32(comp.data());
    out_flags = rd_u32(comp.data() + 4);
    raw.clear();
    raw.reserve(uncomp_size);

    size_t pos = 8;
    out_chunks = 0;
    std::vector<uint8_t> chunk_out;
    while (pos < comp.size()) {
        if (pos + 4 > comp.size()) { err = "Truncated chunk header"; return false; }
        uint32_t csz = rd_u32(comp.data() + pos);
        pos += 4;
        if (pos + csz > comp.size()) { err = "Truncated chunk payload"; return false; }
        std::string zerr;
        if (!artyshock::zlib_inflate(comp.data() + pos, csz, chunk_out, 65536, &zerr)) {
            err = "Inflate error in chunk " + std::to_string(out_chunks) + ": " + zerr;
            return false;
        }
        raw.insert(raw.end(), chunk_out.begin(), chunk_out.end());
        pos += csz;
        ++out_chunks;
    }
    if (raw.size() != uncomp_size) {
        err = "Uncompressed size mismatch: expected " + std::to_string(uncomp_size) +
              ", got " + std::to_string(raw.size());
        return false;
    }
    return true;
}

struct Stats {
    size_t paks = 0;
    size_t records = 0;
    size_t raw_files = 0;
    size_t scenes = 0;
    size_t textures = 0;
    size_t dds_converted = 0;
    size_t sounds = 0;
    size_t shaders = 0;
};

bool unpack_pak_file(const fs::path& pak_path, const fs::path& pak_out_dir,
                     bool convert_assets, Stats& stats, std::string& err) {
    std::vector<uint8_t> raw;
    uint32_t flags = 0;
    size_t chunks = 0;
    if (!decompress_pak_container(pak_path, raw, flags, chunks, err)) return false;

    fs::create_directories(pak_out_dir);
    std::ofstream manifest(pak_out_dir / "manifest.txt");
    manifest << "# ArtyShock PAK Manifest\n"
             << "# Source: " << pak_path.filename().string() << "\n"
             << "# UncompressedSize: " << raw.size() << ", Flags: " << flags
             << ", ZlibChunks: " << chunks << "\n\n";

    std::set<std::string> seen_scenes;
    size_t pos = 0;
    size_t rec_idx = 0;
    size_t shader_idx = 0;
    while (pos < raw.size()) {
        size_t rec_start = pos;
        if (pos + 4 > raw.size()) { err = "Truncated record param count"; return false; }
        uint32_t nparams = rd_u32(raw.data() + pos);
        pos += 4;
        std::vector<ParamVal> params(nparams);
        for (uint32_t i = 0; i < nparams; ++i) {
            if (!read_param(raw.data(), raw.size(), pos, params[i])) {
                err = "Failed reading ParamNode at offset " + std::to_string(pos);
                return false;
            }
        }
        if (params.empty() || params[0].tag != 2) {
            err = "Missing resource type in record at " + std::to_string(rec_start);
            return false;
        }

        uint32_t rt = params[0].u32;
        std::string name = (params.size() > 1) ? params[1].str : "";
        std::string rel = sanitize_rel_path(name);

        manifest << "[" << rec_idx << "] @" << rec_start << " type=" << rt << " name=\"" << name << "\"";

        if (rt == 2) {
            bool cached = (seen_scenes.count(name) > 0);
            if (params.size() > 4) manifest << " submesh=\"" << params[4].str << "\"";
            if (!cached) {
                seen_scenes.insert(name);
                if (pos + 4 > raw.size()) { err = "Truncated type 2 size"; return false; }
                uint32_t sz = rd_u32(raw.data() + pos); pos += 4;
                if (pos + sz > raw.size()) { err = "Truncated type 2 payload"; return false; }
                write_file_bytes(pak_out_dir / "scenes" / (rel + ".geo"), raw.data() + pos, sz);
                if (convert_assets) {
                    write_obj_from_geo212(pak_out_dir / "scenes_obj" / (rel + ".obj"), name, raw.data() + pos, sz);
                }
                manifest << " payload=" << sz << " (extracted .geo)";
                pos += sz;
                ++stats.scenes;
            } else {
                manifest << " payload=0 (cached instance)";
            }
        } else if (rt == 5) {
            if (pos + 4 > raw.size()) { err = "Truncated type 5 meta size"; return false; }
            uint32_t meta_sz = rd_u32(raw.data() + pos); pos += 4;
            if (pos + 29 > raw.size()) { err = "Truncated type 5 header"; return false; }
            const uint8_t* hdr = raw.data() + pos;
            uint32_t bits = rd_u32(hdr + 0);
            uint32_t blk_align = rd_u32(hdr + 4);
            uint32_t nvar = rd_u32(hdr + 8);
            uint32_t rate = rd_u32(hdr + 12);
            pos += 29;
            uint16_t channels = (bits > 0 && blk_align >= bits / 8)
                ? static_cast<uint16_t>(blk_align / (bits / 8))
                : 1;
            if (channels == 0) channels = 1;
            manifest << " meta_sz=" << meta_sz << " rate=" << rate << " bits=" << bits
                     << " ch=" << channels << " variants=" << nvar;
            for (uint32_t v = 0; v < nvar; ++v) {
                if (pos + 4 > raw.size()) { err = "Truncated sound variant name len"; return false; }
                uint32_t flen = rd_u32(raw.data() + pos); pos += 4;
                if (pos + flen + 8 > raw.size()) { err = "Truncated sound variant"; return false; }
                std::string vpath(reinterpret_cast<const char*>(raw.data() + pos), flen);
                pos += flen;
                pos += 4; // float weight
                uint32_t pcm_sz = rd_u32(raw.data() + pos); pos += 4;
                if (pos + pcm_sz > raw.size()) { err = "Truncated sound PCM"; return false; }
                std::string vrel = sanitize_rel_path(vpath);
                write_file_bytes(pak_out_dir / "sounds_raw" / vrel, raw.data() + pos, pcm_sz);
                if (convert_assets) {
                    fs::path wav_p = pak_out_dir / "sounds_wav" / (rel + "_" + std::to_string(v) + "_" + fs::path(vrel).stem().string() + ".wav");
                    write_wav_pcm(wav_p, rate, static_cast<uint16_t>(bits), channels, raw.data() + pos, pcm_sz);
                }
                manifest << "\n    var[" << v << "] \"" << vpath << "\" pcm=" << pcm_sz;
                pos += pcm_sz;
                ++stats.sounds;
            }
        } else {
            if (pos + 4 > raw.size()) { err = "Truncated payload size"; return false; }
            uint32_t sz = rd_u32(raw.data() + pos); pos += 4;
            if (pos + sz > raw.size()) { err = "Truncated payload"; return false; }
            const uint8_t* pl = raw.data() + pos;
            manifest << " payload=" << sz;
            if (rt == 1) {
                write_file_bytes(pak_out_dir / "files" / rel, pl, sz);
                ++stats.raw_files;
            } else if (rt == 3 || rt == 4) {
                write_file_bytes(pak_out_dir / "textures_raw" / (rel + ".arttex"), pl, sz);
                if (convert_assets && write_dds_from_arttex(pak_out_dir / "textures_dds" / (rel + ".dds"), pl, sz)) {
                    ++stats.dds_converted;
                }
                ++stats.textures;
            } else if (rt == 8) {
                std::string sname = rel + "_" + std::to_string(shader_idx++);
                write_file_bytes(pak_out_dir / "shaders" / (sname + ".shbin"), pl, sz);
                std::ostringstream info;
                info << "Technique: " << name << "\nPayloadSize: " << sz << "\nParams:\n";
                for (size_t pi = 2; pi + 1 < params.size(); pi += 2) {
                    info << "  " << params[pi].str << " = " << params[pi + 1].str << "\n";
                }
                std::string istr = info.str();
                write_file_bytes(pak_out_dir / "shaders" / (sname + ".txt"),
                                 reinterpret_cast<const uint8_t*>(istr.data()), istr.size());
                ++stats.shaders;
            } else {
                write_file_bytes(pak_out_dir / ("type_" + std::to_string(rt)) / (rel + "_" + std::to_string(rec_idx) + ".bin"), pl, sz);
            }
            pos += sz;
        }
        manifest << "\n";
        ++rec_idx;
        ++stats.records;
    }

    ++stats.paks;
    return true;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cout << "ArtyShock PAK Unpacker (Lada Racing Club 2005)\n"
                  << "Usage: pak_unpacker <input_pak_or_dir> <output_dir> [--raw]\n";
        return 1;
    }

    fs::path input(argv[1]);
    fs::path output(argv[2]);
    bool convert_assets = true;
    for (int i = 3; i < argc; ++i) {
        if (std::string(argv[i]) == "--raw") convert_assets = false;
    }

    if (!fs::exists(input)) {
        std::cerr << "Input path does not exist: " << input << "\n";
        return 1;
    }

    Stats stats;
    std::string err;
    if (fs::is_regular_file(input)) {
        fs::path out_sub = output / input.stem();
        if (!unpack_pak_file(input, out_sub, convert_assets, stats, err)) {
            std::cerr << "ERROR [" << input << "]: " << err << "\n";
            return 2;
        }
    } else {
        std::vector<fs::path> paks;
        for (const auto& entry : fs::recursive_directory_iterator(input)) {
            if (entry.is_regular_file() && entry.path().extension() == ".pak") {
                paks.push_back(entry.path());
            }
        }
        std::sort(paks.begin(), paks.end());
        for (const auto& p : paks) {
            fs::path rel = fs::relative(p, input);
            fs::path out_sub = output / rel.parent_path() / p.stem();
            if (!unpack_pak_file(p, out_sub, convert_assets, stats, err)) {
                std::cerr << "ERROR [" << p << "]: " << err << "\n";
                return 2;
            }
        }
    }

    std::cout << "Unpacked " << stats.paks << " .pak files (" << stats.records << " records):\n"
              << "  Raw files (.bin/.rff): " << stats.raw_files << "\n"
              << "  3D scenes (.geo):      " << stats.scenes << "\n"
              << "  Textures (.arttex):    " << stats.textures << " (DDS converted: " << stats.dds_converted << ")\n"
              << "  Sound variants:        " << stats.sounds << "\n"
              << "  Shaders/materials:     " << stats.shaders << "\n";
    return 0;
}
