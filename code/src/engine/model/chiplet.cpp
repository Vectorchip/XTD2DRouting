#include "engine/model/chiplet.h"
#include "engine/model/pin.h"

namespace cr {

int Chiplet::pinColCoord(int col_index, bool is_rotated) const {
  Pin *col_pin = nullptr;
  if (!_modules.empty()) {
    col_pin = _modules[0]->pin(0, col_index);
  }
  if (col_pin == nullptr) {
    return 0;
  }
  if (is_rotated) {
    return col_pin->rotatedX();
  }
  if (_direction == Orient::N || _direction == Orient::S) {
    return col_pin->x();
  }
  return col_pin->y();
}

} // namespace cr
