#pragma once

namespace cr {

enum class PinType {
  tx,
  rx,
  other,
};

enum class Orient {
  N,
  E,
  S,
  W,
  FN,
  FE,
  FS,
  FW,
};

enum class Direction {
  Horizon,
  Vertical,
  None,
};

} // namespace cr
