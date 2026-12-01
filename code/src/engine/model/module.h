#pragma once

#include "engine/model/enums.h"
#include "engine/model/pin.h"
#include "engine/model/point.h"
#include "engine/model/track.h"
#include <map>
#include <string>
#include <vector>

namespace cr {

class Chiplet;

class Module {
public:
  Module(int module_id, const std::string &name)
      : _module_id(module_id), _name(name) {}

  ~Module() {
    for (Pin *pin : _pins)
      delete pin;
    for (Track *track : _tracks)
      delete track;
  }

  int moduleId() const { return _module_id; }
  std::string &name() { return _name; }
  const std::string &name() const { return _name; }

  void setChiplet(Chiplet *chiplet) { _parent_chiplet = chiplet; }
  Chiplet *chiplet() const { return _parent_chiplet; }

  Orient relativeEdge() const { return _edge; }
  void setRelativeEdge(Orient edge) { _edge = edge; }
  Orient absEdgeOri() const;

  int offsetLongitudinal() const { return _offset_longitudinal; }
  void setOffsetLongitudinal(int offset) { _offset_longitudinal = offset; }

  int offsetNormal() const { return _offset_normal; }
  void setOffsetNormal(int offset) { _offset_normal = offset; }

  std::vector<Pin *> &pins() { return _pins; }
  void addPin(Pin *pin) {
    _pins.push_back(pin);
    pin->setModule(this);
  }

  void createPinMap() {
    for (Pin *pin : _pins) {
      unsigned int row_col_index =
          (static_cast<unsigned int>(pin->row()) << 16) |
          static_cast<unsigned int>(pin->col());
      _row_col_to_pin_map[row_col_index] = pin;
    }
  }

  Pin *pin(int row, int col) {
    unsigned int index = (static_cast<unsigned int>(row) << 16) |
                         static_cast<unsigned int>(col);
    auto it = _row_col_to_pin_map.find(index);
    return it != _row_col_to_pin_map.end() ? it->second : nullptr;
  }

  void setPinRowNum(int n) { _pin_row_num = n; }
  int pinRowNum() const { return _pin_row_num; }

  void setPinColNum(int n) { _pin_col_num = n; }
  int pinColNum() const { return _pin_col_num; }

  void setHPinPitch(int pitch) { _h_pin_pitch = pitch; }
  int hPinPitch() const { return _h_pin_pitch; }

  void setVPinPitch(int pitch) { _v_pin_pitch = pitch; }
  int vPinPitch() const { return _v_pin_pitch; }

  std::vector<Track *> &tracks() { return _tracks; }
  void addTrack(Track *track) { _tracks.push_back(track); }

  void setTrackColNum(int n) { _track_col_num = n; }
  int trackColNum() const { return _track_col_num; }

  Track *track(int layer, int track_index) {
    return _tracks[_track_col_num * layer + track_index];
  }

  std::string &bumpMap() { return _bump_map_name; }
  void setBumpMap(const std::string &name) { _bump_map_name = name; }

  bool isUCIE() const { return _is_ucie; }
  void setUCIE(bool ucie) { _is_ucie = ucie; }

  Box &boundingBox() { return _bounding_box; }
  void setBoundingBox(const Box &box) { _bounding_box = box; }

  void setVTrackCapacity(int capacity) { _v_track_capacity = capacity; }
  int vTrackCapacity() const { return _v_track_capacity; }
  void setHTrackCapacity(int capacity) { _h_track_capacity = capacity; }
  int hTrackCapacity() const { return _h_track_capacity; }

  void setViaSize(int size) { _via_size = size; }
  int viaSize() const { return _via_size; }
  void setViaSpacing(int spacing) { _via_spacing = spacing; }
  int viaSpacing() const { return _via_spacing; }

private:
  int _module_id = -1;
  std::string _name;
  Chiplet *_parent_chiplet = nullptr;
  Orient _edge = Orient::N;
  int _offset_longitudinal = 0;
  int _offset_normal = 0;
  int _pin_row_num = 0;
  int _pin_col_num = 0;
  int _track_col_num = 0;
  int _h_pin_pitch = 0;
  int _v_pin_pitch = 0;
  bool _is_ucie = false;
  std::string _bump_map_name;
  std::vector<Pin *> _pins;
  std::map<unsigned int, Pin *> _row_col_to_pin_map;
  std::vector<Track *> _tracks;
  Box _bounding_box;

  int _v_track_capacity = 0;
  int _h_track_capacity = 0;
  int _via_size = 0;
  int _via_spacing = 0;
};

} // namespace cr
