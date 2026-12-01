#pragma once

#include "engine/model/enums.h"
#include "engine/model/point.h"
#include <vector>

namespace cr {

Orient oppositeOrient(Orient ori);
std::vector<Point> getCrossingPoints(const std::vector<Point> &points1,
                                     const std::vector<Point> &points2);

} // namespace cr
