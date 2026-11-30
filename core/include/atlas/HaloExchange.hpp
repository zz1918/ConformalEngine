#pragma once

#include "atlas/ConformalCube.hpp"

#include <array>

struct EdgeNeighbor {
    int target_face = 0;
    int edge_rotation = 0;
};

class HaloExchange {
public:
    explicit HaloExchange(ConformalCube& cube);

    void exchange();
    void exchangeVectorField();

private:
    ConformalCube& cube_;
};
