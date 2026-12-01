#include "engine/model/pin.h"
#include "engine/model/net.h"

namespace cr {

Pin *Pin::connectedPin() {
  if (_net == nullptr)
    return nullptr;
  if (_net->pin0() == this)
    return _net->pin1();
  return _net->pin0();
}

} // namespace cr
