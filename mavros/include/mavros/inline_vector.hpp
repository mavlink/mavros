/*
 * Copyright 2026 Vladimir Ermakov.
 *
 * This file is part of the mavros package and subject to the license terms
 * in the top-level LICENSE file of the mavros repository.
 * https://github.com/mavlink/mavros/tree/master/LICENSE.md
 */
/**
 * @brief Portable inline buffer (small vector)
 * @file inline_vector.hpp
 * @author Vladimir Ermakov <vooon341@gmail.com>
 *
 * The container lives in libmavconn now, which uses it too.
 * This header keeps the old name working.
 *
 * @addtogroup mavutils
 * @{
 */

#pragma once

#ifndef MAVROS__INLINE_VECTOR_HPP_
#define MAVROS__INLINE_VECTOR_HPP_

#include "mavconn/inline_vector.hpp"

namespace mavros
{
namespace utils
{

using mavconn::utils::InlineVector;

}   // namespace utils
}   // namespace mavros

#endif  // MAVROS__INLINE_VECTOR_HPP_
