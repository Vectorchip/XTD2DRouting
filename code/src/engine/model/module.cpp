#include "engine/model/module.h"
#include "engine/model/chiplet.h"

namespace cr {

Orient Module::absEdgeOri() const {
  if (!_parent_chiplet) {
    return _edge;
  }

  const Orient chiplet_direction = _parent_chiplet->direction();
  const Orient relative_edge = _edge;

  switch (chiplet_direction) {
  case Orient::N:
    return relative_edge;

  case Orient::E:
    switch (relative_edge) {
    case Orient::N: return Orient::E;
    case Orient::E: return Orient::S;
    case Orient::S: return Orient::W;
    case Orient::W: return Orient::N;
    case Orient::FN: return Orient::FE;
    case Orient::FE: return Orient::FS;
    case Orient::FS: return Orient::FW;
    case Orient::FW: return Orient::FN;
    }
    break;

  case Orient::S:
    switch (relative_edge) {
    case Orient::N: return Orient::S;
    case Orient::E: return Orient::W;
    case Orient::S: return Orient::N;
    case Orient::W: return Orient::E;
    case Orient::FN: return Orient::FS;
    case Orient::FE: return Orient::FW;
    case Orient::FS: return Orient::FN;
    case Orient::FW: return Orient::FE;
    }
    break;

  case Orient::W:
    switch (relative_edge) {
    case Orient::N: return Orient::W;
    case Orient::E: return Orient::N;
    case Orient::S: return Orient::E;
    case Orient::W: return Orient::S;
    case Orient::FN: return Orient::FW;
    case Orient::FE: return Orient::FN;
    case Orient::FS: return Orient::FE;
    case Orient::FW: return Orient::FS;
    }
    break;

  default:
    return relative_edge;
  }
  return relative_edge;
}

} // namespace cr
