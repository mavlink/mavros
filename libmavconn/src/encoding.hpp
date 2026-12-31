//
// libmavconn
// Copyright 2026 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

#pragma once
#ifndef MAVCONN__ENCODING_HPP_
#define MAVCONN__ENCODING_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace mavconn
{

//! Encode bytes as base64
std::string base64_encode(const uint8_t * data, size_t len);

//! false on wrong length or a non-hex character
bool hex_decode(std::string_view hex, uint8_t * out, size_t out_len);

}  // namespace mavconn

#endif  // MAVCONN__ENCODING_HPP_
