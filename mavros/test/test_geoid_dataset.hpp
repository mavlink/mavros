//
// mavros
// Copyright 2026 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * UAS loads the egm96-5 geoid model on construction and throws without it.
 *
 * The dataset is not a package dependency (it is installed by
 * install_geographiclib_datasets.sh), so it is missing on the ROS build farm.
 * Tests which construct a UAS skip themselves there instead of failing.
 */

#pragma once

#include <gtest/gtest.h>

#include <exception>

#include "GeographicLib/Geoid.hpp"

namespace mavros
{
namespace uas
{

//! Check that the geoid model used by UAS can be loaded.
inline bool geoid_dataset_available()
{
  static const bool available = [] {
      try {
        GeographicLib::Geoid geoid("egm96-5");
        return true;
      } catch (const std::exception &) {
        return false;
      }
    }();

  return available;
}

//! Skip the current test if UAS can't be constructed.
//  Call it from the fixture constructor: gtest then runs neither SetUp() nor the test body.
inline void skip_without_geoid_dataset()
{
  if (!geoid_dataset_available()) {
    GTEST_SKIP() <<
      "GeographicLib egm96-5 geoid dataset is not installed, UAS can't be created. "
      "Run install_geographiclib_datasets.sh to enable this test.";
  }
}

}  // namespace uas
}  // namespace mavros
