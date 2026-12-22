#pragma once

#include <algorithm>
#include <array>
#include <cstdint>

namespace gateway
{
using Packet = std::array<uint8_t, 13>;
struct Frame
{
  uint32_t id{};
  bool extended{};
  std::array<uint8_t, 8> data{};
};

inline Packet pack(const Frame & frame)
{
  Packet bytes{};
  bytes[0] = frame.extended ? 0x88 : 0x08;
  for (unsigned i = 0; i < 4; ++i) bytes[1 + i] = frame.id >> (24 - 8 * i);
  std::copy(frame.data.begin(), frame.data.end(), bytes.begin() + 5);
  return bytes;
}

inline bool unpack(const Packet & bytes, Frame & frame)
{
  if (bytes[0] != 0x08 && bytes[0] != 0x88) return false;
  frame.extended = bytes[0] == 0x88;
  frame.id = 0;
  for (unsigned i = 1; i <= 4; ++i) frame.id = (frame.id << 8) | bytes[i];
  if (frame.id > (frame.extended ? 0x1fffffffU : 0x7ffU)) return false;
  std::copy(bytes.begin() + 5, bytes.end(), frame.data.begin());
  return true;
}
}  // namespace gateway
