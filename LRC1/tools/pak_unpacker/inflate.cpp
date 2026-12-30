#include "inflate.hpp"

#include <algorithm>
#include <array>
#include <cstring>

namespace artyshock {
namespace {

struct BitReader {
    const uint8_t* data;
    size_t len;
    size_t byte_pos = 0;
    uint32_t bit_buf = 0;
    int bit_cnt = 0;

    bool ensure(int n) {
        while (bit_cnt < n) {
            if (byte_pos >= len) return false;
            bit_buf |= static_cast<uint32_t>(data[byte_pos++]) << bit_cnt;
            bit_cnt += 8;
        }
        return true;
    }

    bool read_bits(int n, uint32_t& val) {
        if (!ensure(n)) return false;
        val = bit_buf & ((1u << n) - 1u);
        bit_buf >>= n;
        bit_cnt -= n;
        return true;
    }

    void align_byte() {
        int drop = bit_cnt & 7;
        bit_buf >>= drop;
        bit_cnt -= drop;
    }

    bool read_bytes(uint8_t* dst, size_t count) {
        align_byte();
        while (count > 0 && bit_cnt >= 8) {
            *dst++ = static_cast<uint8_t>(bit_buf & 0xFFu);
            bit_buf >>= 8;
            bit_cnt -= 8;
            --count;
        }
        if (byte_pos + count > len) return false;
        if (count > 0) {
            std::memcpy(dst, data + byte_pos, count);
            byte_pos += count;
        }
        return true;
    }
};

struct HuffTable {
    static constexpr int MAX_BITS = 15;
    std::array<int, MAX_BITS + 1> count{};
    std::array<int, MAX_BITS + 1> first_code{};
    std::array<int, MAX_BITS + 1> first_sym{};
    std::vector<uint16_t> symbols;

    bool build(const int* lengths, int num_syms) {
        count.fill(0);
        for (int i = 0; i < num_syms; ++i) {
            if (lengths[i] < 0 || lengths[i] > MAX_BITS) return false;
            if (lengths[i] > 0) ++count[lengths[i]];
        }
        int code = 0;
        int idx = 0;
        first_code[0] = 0;
        first_sym[0] = 0;
        for (int bits = 1; bits <= MAX_BITS; ++bits) {
            code = (code + count[bits - 1]) << 1;
            first_code[bits] = code;
            first_sym[bits] = idx;
            idx += count[bits];
        }
        symbols.resize(idx);
        std::array<int, MAX_BITS + 1> offs = first_sym;
        for (int i = 0; i < num_syms; ++i) {
            int len = lengths[i];
            if (len > 0) {
                symbols[offs[len]++] = static_cast<uint16_t>(i);
            }
        }
        return true;
    }

    bool decode(BitReader& br, int& sym) const {
        int code = 0;
        for (int bits = 1; bits <= MAX_BITS; ++bits) {
            uint32_t b = 0;
            if (!br.read_bits(1, b)) return false;
            code = (code << 1) | static_cast<int>(b);
            int cnt = count[bits];
            if (cnt > 0) {
                int delta = code - first_code[bits];
                if (delta >= 0 && delta < cnt) {
                    sym = symbols[first_sym[bits] + delta];
                    return true;
                }
            }
        }
        return false;
    }
};

uint32_t adler32(const uint8_t* data, size_t len) {
    constexpr uint32_t MOD = 65521;
    uint32_t s1 = 1, s2 = 0;
    for (size_t i = 0; i < len; ++i) {
        s1 = (s1 + data[i]) % MOD;
        s2 = (s2 + s1) % MOD;
    }
    return (s2 << 16) | s1;
}

} // namespace

bool zlib_inflate(const uint8_t* src, size_t src_len,
                  std::vector<uint8_t>& out,
                  size_t expected_size,
                  std::string* err) {
    auto fail = [&](const char* msg) {
        if (err) *err = msg;
        return false;
    };

    if (!src || src_len < 6) return fail("Input too short for zlib stream");

    uint8_t cmf = src[0];
    uint8_t flg = src[1];
    if ((cmf & 0x0F) != 8) return fail("Unsupported zlib compression method");
    if (((static_cast<uint32_t>(cmf) << 8) | flg) % 31 != 0)
        return fail("Invalid zlib header checksum");
    if (flg & 0x20) return fail("Preset dictionary (FDICT) not supported");

    out.clear();
    if (expected_size > 0) out.reserve(expected_size);

    BitReader br{src + 2, src_len - 2};

    static const int len_base[29] = {
        3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31,
        35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258
    };
    static const int len_extra[29] = {
        0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
        3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0
    };
    static const int dist_base[30] = {
        1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193,
        257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577
    };
    static const int dist_extra[30] = {
        0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6,
        7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13
    };
    static const int cl_order[19] = {
        16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15
    };

    uint32_t bfinal = 0;
    do {
        uint32_t btype = 0;
        if (!br.read_bits(1, bfinal) || !br.read_bits(2, btype))
            return fail("Unexpected EOF in deflate block header");

        if (btype == 0) {
            uint8_t hdr[4];
            if (!br.read_bytes(hdr, 4)) return fail("Unexpected EOF in stored block");
            uint16_t len = static_cast<uint16_t>(hdr[0] | (hdr[1] << 8));
            uint16_t nlen = static_cast<uint16_t>(hdr[2] | (hdr[3] << 8));
            if (static_cast<uint16_t>(~len) != nlen)
                return fail("Corrupt stored block length");
            size_t old_sz = out.size();
            out.resize(old_sz + len);
            if (!br.read_bytes(out.data() + old_sz, len))
                return fail("Unexpected EOF in stored block payload");
        } else if (btype == 1 || btype == 2) {
            HuffTable litlen_tbl, dist_tbl;
            if (btype == 1) {
                std::array<int, 288> ll{};
                for (int i = 0; i <= 143; ++i) ll[i] = 8;
                for (int i = 144; i <= 255; ++i) ll[i] = 9;
                for (int i = 256; i <= 279; ++i) ll[i] = 7;
                for (int i = 280; i <= 287; ++i) ll[i] = 8;
                std::array<int, 32> dl{};
                dl.fill(5);
                litlen_tbl.build(ll.data(), 288);
                dist_tbl.build(dl.data(), 32);
            } else {
                uint32_t hlit = 0, hdist = 0, hclen = 0;
                if (!br.read_bits(5, hlit) || !br.read_bits(5, hdist) || !br.read_bits(4, hclen))
                    return fail("Unexpected EOF in dynamic Huffman header");
                hlit += 257;
                hdist += 1;
                hclen += 4;
                if (hlit > 286 || hdist > 30) return fail("Invalid Huffman table sizes");

                std::array<int, 19> cl_lens{};
                for (uint32_t i = 0; i < hclen; ++i) {
                    uint32_t v = 0;
                    if (!br.read_bits(3, v)) return fail("Unexpected EOF reading code lengths");
                    cl_lens[cl_order[i]] = static_cast<int>(v);
                }
                HuffTable cl_tbl;
                if (!cl_tbl.build(cl_lens.data(), 19))
                    return fail("Failed to build code-length Huffman table");

                std::vector<int> combined(hlit + hdist, 0);
                size_t pos = 0;
                while (pos < combined.size()) {
                    int sym = 0;
                    if (!cl_tbl.decode(br, sym)) return fail("Invalid code-length symbol");
                    if (sym < 16) {
                        combined[pos++] = sym;
                    } else {
                        int rep = 0;
                        int val = 0;
                        uint32_t extra = 0;
                        if (sym == 16) {
                            if (pos == 0 || !br.read_bits(2, extra)) return fail("Invalid repeat code 16");
                            val = combined[pos - 1];
                            rep = 3 + static_cast<int>(extra);
                        } else if (sym == 17) {
                            if (!br.read_bits(3, extra)) return fail("Invalid repeat code 17");
                            rep = 3 + static_cast<int>(extra);
                        } else if (sym == 18) {
                            if (!br.read_bits(7, extra)) return fail("Invalid repeat code 18");
                            rep = 11 + static_cast<int>(extra);
                        } else {
                            return fail("Unknown code-length symbol");
                        }
                        if (pos + rep > combined.size()) return fail("Code-length repeat overflow");
                        for (int r = 0; r < rep; ++r) combined[pos++] = val;
                    }
                }
                if (!litlen_tbl.build(combined.data(), static_cast<int>(hlit)) ||
                    !dist_tbl.build(combined.data() + hlit, static_cast<int>(hdist)))
                    return fail("Failed to build dynamic Huffman tables");
            }

            while (true) {
                int sym = 0;
                if (!litlen_tbl.decode(br, sym)) return fail("Invalid lit/len symbol");
                if (sym < 256) {
                    out.push_back(static_cast<uint8_t>(sym));
                } else if (sym == 256) {
                    break;
                } else {
                    int lidx = sym - 257;
                    if (lidx < 0 || lidx >= 29) return fail("Invalid length code");
                    uint32_t lextra = 0;
                    if (len_extra[lidx] > 0 && !br.read_bits(len_extra[lidx], lextra))
                        return fail("Unexpected EOF in length extra bits");
                    size_t match_len = static_cast<size_t>(len_base[lidx] + lextra);

                    int dsym = 0;
                    if (!dist_tbl.decode(br, dsym)) return fail("Invalid distance symbol");
                    if (dsym < 0 || dsym >= 30) return fail("Invalid distance code");
                    uint32_t dextra = 0;
                    if (dist_extra[dsym] > 0 && !br.read_bits(dist_extra[dsym], dextra))
                        return fail("Unexpected EOF in distance extra bits");
                    size_t dist = static_cast<size_t>(dist_base[dsym] + dextra);
                    if (dist == 0 || dist > out.size()) return fail("Invalid back-reference distance");

                    for (size_t k = 0; k < match_len; ++k) {
                        uint8_t b = out[out.size() - dist];
                        out.push_back(b);
                    }
                }
            }
        } else {
            return fail("Reserved deflate block type 3");
        }
    } while (!bfinal);

    uint8_t trailer[4];
    if (!br.read_bytes(trailer, 4)) return fail("Missing zlib Adler-32 trailer");
    uint32_t expected_adler = (static_cast<uint32_t>(trailer[0]) << 24) |
                              (static_cast<uint32_t>(trailer[1]) << 16) |
                              (static_cast<uint32_t>(trailer[2]) << 8) |
                               static_cast<uint32_t>(trailer[3]);
    uint32_t actual_adler = adler32(out.data(), out.size());
    if (expected_adler != actual_adler) return fail("Zlib Adler-32 checksum mismatch");

    return true;
}

} // namespace artyshock
