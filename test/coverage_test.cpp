// SPDX-License-Identifier: Apache-2.0
#include "gz_cesium/coverage.hpp"
#include "gz_cesium/pinned_selection.hpp"
#include <gtest/gtest.h>
#include <numbers>

namespace cs = Cesium3DTilesSelection;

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

TEST(StartupCoverage, SamplesCornersInTheVehiclesHeading) {
  const auto narrowStrip = [](double x, double y) -> std::optional<double> {
    if (std::abs(x - 10.) > .8 || std::abs(y + 3.) > 1.1) return {};
    return 2.;
  };
  EXPECT_FALSE(gz_cesium::footprintHeight(10., -3., 0., narrowStrip));
  EXPECT_EQ(gz_cesium::footprintHeight(10., -3., std::numbers::pi / 2., narrowStrip), 2.);
}

TEST(PinnedSelection, RetainsSiblingsOnlyWhileAReplacementIsBlocked) {
  cs::Tile root(nullptr);
  std::vector<cs::Tile> children;
  children.emplace_back(nullptr);
  children.emplace_back(nullptr);
  root.createChildTiles(std::move(children));
  const auto& child = root.getChildren()[0];
  const auto& sibling = root.getChildren()[1];
  gz_cesium::PinnedSelection selection;
  selection.pin(child);
  EXPECT_TRUE(selection.select(child));
  EXPECT_TRUE(selection.select(sibling));
  EXPECT_FALSE(selection.retainPrevious(sibling));
  EXPECT_FALSE(selection.select(root));
  EXPECT_TRUE(selection.retainPrevious(sibling));
  gz_cesium::PinnedSelection released;
  EXPECT_TRUE(released.select(root));
  EXPECT_FALSE(released.retainPrevious(sibling));
}

TEST(PinnedSelection, UsesTheAncestorsRefinementMode) {
  cs::Tile root(nullptr);
  root.setRefine(cs::TileRefine::Add);
  std::vector<cs::Tile> children, grandchildren;
  children.emplace_back(nullptr);
  grandchildren.emplace_back(nullptr);
  root.createChildTiles(std::move(children));
  auto& middle = root.getChildren()[0];
  middle.setRefine(cs::TileRefine::Replace);
  middle.createChildTiles(std::move(grandchildren));
  auto& leaf = middle.getChildren()[0];
  leaf.setRefine(cs::TileRefine::Add);
  gz_cesium::PinnedSelection pinnedRoot, pinnedMiddle, pinnedLeaf;
  pinnedRoot.pin(root);
  pinnedMiddle.pin(middle);
  pinnedLeaf.pin(leaf);
  EXPECT_TRUE(pinnedRoot.select(middle));
  EXPECT_TRUE(pinnedRoot.select(leaf));
  EXPECT_TRUE(pinnedMiddle.select(root));
  EXPECT_FALSE(pinnedMiddle.select(leaf));
  EXPECT_TRUE(pinnedLeaf.select(root));
  EXPECT_FALSE(pinnedLeaf.select(middle));
}
