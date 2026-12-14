// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <Cesium3DTilesSelection/Tile.h>
#include <unordered_set>

namespace gz_cesium {
// A frame-local index. The active, pinned and selected records own the tiles.
// An ancestor's refinement mode determines whether its content coexists with
// its descendants, even when a descendant uses a different refinement mode.
class PinnedSelection {
  using Tile = Cesium3DTilesSelection::Tile;
  using Refine = Cesium3DTilesSelection::TileRefine;
  std::unordered_set<const Tile*> pinnedParents_, refinedParents_, heldParents_;

 public:
  void pin(const Tile& tile) {
    if (tile.getRefine() == Refine::Replace) pinnedParents_.insert(&tile);
    for (auto* p = tile.getParent(); p; p = p->getParent())
      if (p->getRefine() == Refine::Replace && !refinedParents_.insert(p).second) break;
  }

  bool select(const Tile& tile) {
    if (refinedParents_.contains(&tile)) {
      // Native replaced the entire subtree with this coarser tile. Retain
      // its previous coverage while a pin prevents that replacement.
      heldParents_.insert(&tile);
      return false;
    }
    if (pinnedParents_.empty()) return true;
    for (auto* p = tile.getParent(); p; p = p->getParent())
      if (pinnedParents_.contains(p)) return false;
    return true;
  }

  bool retainPrevious(const Tile& tile) const {
    if (heldParents_.empty()) return false;
    for (auto* p = tile.getParent(); p; p = p->getParent())
      if (heldParents_.contains(p)) return true;
    return false;
  }
};
}  // namespace gz_cesium
