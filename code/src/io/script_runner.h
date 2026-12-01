#pragma once

#include "engine/router.h"
#include "native_db/native_db.h"
#include <memory>
#include <string>
#include <vector>

namespace d2d {
namespace io {

class ScriptRunner {
public:
  ScriptRunner() = default;

  bool runScriptFile(const std::string &script_path);
  bool executeCommand(const std::vector<std::string> &args);

  static void printUsage(const std::string &prog_name);

private:
  bool handleReadLef(const std::vector<std::string> &args);
  bool handleReadDef(const std::vector<std::string> &args);
  bool handleReadChipletYaml(const std::vector<std::string> &args);
  bool handleCd(const std::vector<std::string> &args);
  bool handleChipletGr(const std::vector<std::string> &args);
  bool handleWriteDef(const std::vector<std::string> &args);
  bool handleWritePortLocation(const std::vector<std::string> &args);

  db::DesignDB db_;
  std::unique_ptr<D2DRouter> router_;
};

} // namespace io
} // namespace d2d
