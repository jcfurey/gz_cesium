// SPDX-License-Identifier: Apache-2.0
#include "gz_cesium/coverage.hpp"
#include <gtest/gtest.h>

TEST(StartupCoverage, RequiresEveryRequestedDynamicModel) {
  gz_cesium::StartupCoverage coverage;
  for (int i = 0; i < 6; ++i) {
    coverage.begin({"d3", "ctl"});
    if (i) {
      coverage.observe("ctl");
      coverage.observe("ctl");
      coverage.observe("other");
    }
    EXPECT_TRUE(coverage.missing().contains("d3"));
    EXPECT_FALSE(coverage.update(true));
  }
  for (int i = 0; i < 8; ++i) {
    coverage.begin({"d3", "ctl"});
    coverage.observe("ctl");
    if (i != 2) coverage.observe("d3");
    EXPECT_EQ(coverage.update(i != 4), i == 7);
  }
}

TEST(StartupCoverage, AllowsOriginViewWhenNoNamesRequested) {
  gz_cesium::StartupCoverage coverage;
  coverage.begin({});
  EXPECT_FALSE(coverage.update(true));
  EXPECT_FALSE(coverage.update(true));
  EXPECT_TRUE(coverage.update(true));
}
