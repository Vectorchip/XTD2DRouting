#include "engine/model/util.h"
#include <algorithm>

namespace cr {

Orient oppositeOrient(Orient ori) {
  switch (ori) {
  case Orient::N:
    return Orient::S;
  case Orient::E:
    return Orient::W;
  case Orient::S:
    return Orient::N;
  case Orient::W:
    return Orient::E;
  case Orient::FN:
    return Orient::FS;
  case Orient::FE:
    return Orient::FW;
  case Orient::FS:
    return Orient::FN;
  case Orient::FW:
    return Orient::FE;
  }
  return Orient::N;
}

std::vector<Point> getCrossingPoints(const std::vector<Point> &points1,
                                     const std::vector<Point> &points2) {
  auto crossProduct = [](const Point &a, const Point &b) -> long long {
    return static_cast<long long>(a.x) * b.y -
           static_cast<long long>(a.y) * b.x;
  };

  auto isPointOnSegment = [&crossProduct](const Point &p, const Point &A,
                                          const Point &B) -> bool {
    Point vecAB{B.x - A.x, B.y - A.y};
    Point vecAP{p.x - A.x, p.y - A.y};
    if (crossProduct(vecAB, vecAP) != 0)
      return false;
    if (p.x < std::min(A.x, B.x) || p.x > std::max(A.x, B.x))
      return false;
    if (p.y < std::min(A.y, B.y) || p.y > std::max(A.y, B.y))
      return false;
    return true;
  };

  auto computeSegmentIntersection =
      [&crossProduct, &isPointOnSegment](const Point &A, const Point &B,
                                         const Point &C,
                                         const Point &D) -> std::vector<Point> {
    std::vector<Point> res;
    const double dx1 = B.x - A.x;
    const double dy1 = B.y - A.y;
    const double dx2 = D.x - C.x;
    const double dy2 = D.y - C.y;
    const double det = dx1 * dy2 - dx2 * dy1;

    if (det != 0.0) {
      const double t_num = (C.x - A.x) * dy2 - (C.y - A.y) * dx2;
      const double s_num = (C.x - A.x) * dy1 - (C.y - A.y) * dx1;
      const bool t_in_range = (det > 0) ? (t_num >= 0 && t_num <= det)
                                        : (t_num <= 0 && t_num >= det);
      const bool s_in_range = (det > 0) ? (s_num >= 0 && s_num <= det)
                                        : (s_num <= 0 && s_num >= det);
      if (t_in_range && s_in_range) {
        const double numerator_x =
            static_cast<long long>(A.x) * det + t_num * dx1;
        const double numerator_y =
            static_cast<long long>(A.y) * det + t_num * dy1;
        res.emplace_back(static_cast<int>(numerator_x / det),
                         static_cast<int>(numerator_y / det));
      }
    } else {
      Point vecAB{B.x - A.x, B.y - A.y};
      Point vecAC{C.x - A.x, C.y - A.y};
      if (crossProduct(vecAB, vecAC) != 0)
        return res;
      if (isPointOnSegment(A, C, D))
        res.push_back(A);
      if (isPointOnSegment(B, C, D))
        res.push_back(B);
      if (isPointOnSegment(C, A, B))
        res.push_back(C);
      if (isPointOnSegment(D, A, B))
        res.push_back(D);
    }
    return res;
  };

  std::vector<Point> result;
  for (size_t i = 0; i + 1 < points1.size(); ++i) {
    for (size_t j = 0; j + 1 < points2.size(); ++j) {
      auto crossings = computeSegmentIntersection(points1[i], points1[i + 1],
                                                  points2[j], points2[j + 1]);
      result.insert(result.end(), crossings.begin(), crossings.end());
    }
  }

  std::sort(result.begin(), result.end(), [](const Point &a, const Point &b) {
    return a.x < b.x || (a.x == b.x && a.y < b.y);
  });
  result.erase(std::unique(result.begin(), result.end()), result.end());
  return result;
}

} // namespace cr
