#pragma once

#include "native_db/native_db.h"
#include <string>

namespace d2d {
namespace io {

bool loadChipletSystemYaml(db::DesignDB &db,
                           const std::string &system_yaml_path,
                           const std::string &chiplet_yaml_dir);

} // namespace io
} // namespace d2d
