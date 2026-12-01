#include "engine/model/track.h"
#include "engine/model/chiplet.h"
#include "engine/model/module.h"

namespace cr {

Track::Track(Module *module, Layer *layer)
    : _chiplet(module ? module->chiplet() : nullptr), _module(module),
      _layer(layer) {}

void Track::addPin(Pin *pin) {
  EP *ep = new EP(pin);
  ep->_at_track_left = (ep->_col < _index);
  auto it = _eps.begin();
  for (; it != _eps.end(); ++it) {
    if (*ep < *(*it))
      break;
  }
  _eps.insert(it, ep);
  _nets.push_back(pin->net());
}

Box Track::getRotatedBoundingBox() const {
  Box box;
  const Box &chiplet_box = _chiplet->rotatedBoundingBox();
  const int upper_y = chiplet_box.ury;
  const int lower_y = chiplet_box.lly;

  Module *module = _module;
  if (!module) {
    if (!_chiplet->modules().empty()) {
      module = _chiplet->modules()[0];
    } else {
      box.set(chiplet_box.llx, chiplet_box.urx, lower_y, upper_y);
      return box;
    }
  }

  const int pin_col_num = module->pinColNum();
  int upper_x = 0;
  int lower_x = 0;

  if (_index == 0) {
    lower_x = chiplet_box.llx;
    upper_x = _chiplet->pinColCoord(_index, true);
  } else if (_index == pin_col_num) {
    upper_x = chiplet_box.urx;
    lower_x = _chiplet->pinColCoord(_index - 1, true);
  } else {
    upper_x = _chiplet->pinColCoord(_index, true);
    lower_x = _chiplet->pinColCoord(_index - 1, true);
  }
  box.set(lower_x, upper_x, lower_y, upper_y);
  return box;
}

} // namespace cr
