// Shared procedural world for the render scene tests (generated once per process, seed of docs/physics/world.md).
#pragma once
#include "world/world.h"

namespace trike::render::test {

inline const World& sceneWorld() {
    static const World w = [] {
        WorldConfig c;
        c.seed = 20261216;
        return World::generate(c);
    }();
    return w;
}

}  // namespace trike::render::test
