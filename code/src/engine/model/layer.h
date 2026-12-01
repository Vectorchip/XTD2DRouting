#pragma once

#include <string>
#include <vector>

namespace cr {

class Net;
class Track;

class Layer {
public:
  explicit Layer(int z) : _z(z) {}

  std::vector<Net *> &nets() { return _nets; }
  Net *net(int i) { return _nets[i]; }
  int layerZ() const { return _z; }

  int minPitch() const { return _min_pitch; }
  void setMinPitch(int min_pitch) { _min_pitch = min_pitch; }

  void setViaSpacing(int spacing) { _via_spacing = spacing; }
  int viaSpacing() const { return _via_spacing; }

  void setViaSize(int via_size) { _via_size = via_size; }
  int viaSize() const { return _via_size; }

  void setWireWidth(int wire_width) { _wire_width = wire_width; }
  int wireWidth() const { return _wire_width; }

  void setName(const std::string &name) { _name = name; }
  std::string &name() { return _name; }
  const std::string &name() const { return _name; }

  int netNum() const { return static_cast<int>(_nets.size()); }
  void addNet(Net *net) { _nets.push_back(net); }

  std::vector<Track *> &tracks() { return _tracks; }
  Track *track(int i) { return _tracks[i]; }
  int trackNum() const { return static_cast<int>(_tracks.size()); }
  void addTrack(Track *track) { _tracks.push_back(track); }

private:
  int _z;
  std::string _name;
  int _min_pitch = 0;
  int _via_spacing = 0;
  int _via_size = 0;
  int _wire_width = 0;
  std::vector<Net *> _nets;
  std::vector<Track *> _tracks;
};

} // namespace cr
