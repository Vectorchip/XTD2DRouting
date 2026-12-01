#pragma once

#include "native_db/native_db.h"
#include <string>

namespace d2d {
namespace io {

bool readDef(const std::string &path, db::DesignDB &db);
bool writeDef(const std::string &path, const db::DesignDB &db);

} // namespace io
} // namespace d2d
