//
// libmavconn
// Copyright 2026 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

#include "encoding.hpp"

namespace mavconn
{

static int hex_nibble(char c)
{
  if (c >= '0' && c <= '9') {
    return c - '0';
  }
  if (c >= 'a' && c <= 'f') {
    return c - 'a' + 10;
  }
  if (c >= 'A' && c <= 'F') {
    return c - 'A' + 10;
  }
  return -1;
}

bool hex_decode(std::string_view hex, uint8_t * out, size_t out_len)
{
  if (hex.size() % 2 != 0 || hex.size() / 2 != out_len ||
    (out_len != 0 && out == nullptr))
  {
    return false;
  }
  for (size_t i = 0; i < out_len; i++) {
    if (hex_nibble(hex[2 * i]) < 0 || hex_nibble(hex[2 * i + 1]) < 0) {
      return false;
    }
  }
  for (size_t i = 0; i < out_len; i++) {
    out[i] = static_cast<uint8_t>(
      (hex_nibble(hex[2 * i]) << 4) | hex_nibble(hex[2 * i + 1]));
  }
  return true;
}

}  // namespace mavconn
