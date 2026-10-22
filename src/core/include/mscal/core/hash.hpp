#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace mscal {

// Incremental SHA-256 (FIPS 180-4). Used for content hashes and dataset fingerprints.
class Sha256 {
 public:
  Sha256();
  void update(const void* data, std::size_t size);
  void update(std::string_view s) { update(s.data(), s.size()); }
  std::string hex_digest();  // finalizes; call once

 private:
  void transform(const std::uint8_t* block);
  std::uint32_t h_[8];
  std::uint8_t buf_[64];
  std::size_t buf_len_ = 0;
  std::uint64_t total_len_ = 0;
  bool finalized_ = false;
};

std::string sha256_hex(std::string_view data);

// CRC-32 (IEEE 802.3, reflected, as used by zlib). Used per event-log line.
std::uint32_t crc32(std::string_view data);

}  // namespace mscal
