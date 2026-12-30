#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace artyshock {

/// Decompresses a raw RFC 1950 (zlib-wrapped) deflate stream into `out`.
/// If `expected_size > 0`, reserves `expected_size` bytes up front.
/// Returns true on success; on failure sets `err` and returns false.
bool zlib_inflate(const uint8_t* src, size_t src_len,
                  std::vector<uint8_t>& out,
                  size_t expected_size = 0,
                  std::string* err = nullptr);

} // namespace artyshock
