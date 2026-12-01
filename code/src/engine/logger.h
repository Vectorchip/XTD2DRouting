#pragma once

#include <iostream>
#include <sstream>
#include <string>

namespace d2d {

class Logger {
public:
  explicit Logger(int verbosity = 1) : verbosity_(verbosity) {}

  void setVerbosity(int verbosity) { verbosity_ = verbosity; }
  int verbosity() const { return verbosity_; }

  void info(const std::string &msg) const {
    if (verbosity_ >= 1) {
      std::cout << "[INFO] " << msg << std::endl;
    }
  }

  void warn(const std::string &msg) const {
    std::cerr << "[WARN] " << msg << std::endl;
  }

  void error(const std::string &msg) const {
    std::cerr << "[ERROR] " << msg << std::endl;
  }

private:
  int verbosity_ = 1;
};

} // namespace d2d
