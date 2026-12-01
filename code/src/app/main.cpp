#include "io/script_runner.h"

#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>

#ifndef _WIN32
#include <stdlib.h>
#endif

int main(int argc, char **argv) {
#if !defined(_WIN32) && defined(MINDOPT_DEFAULT_LIB_DIR)
  const char *libmilp_env = std::getenv("LIBMILP_PATH");
  std::error_code ec;
  if (!libmilp_env || libmilp_env[0] == '\0' ||
      !std::filesystem::exists(libmilp_env, ec)) {
    if (std::filesystem::exists(MINDOPT_DEFAULT_LIB_DIR, ec)) {
      setenv("LIBMILP_PATH", MINDOPT_DEFAULT_LIB_DIR, 1);
    }
  }
#endif

  if (argc < 2) {
    d2d::io::ScriptRunner::printUsage(argv[0]);
    return 1;
  }

  const std::string arg1(argv[1]);
  if (arg1 == "--help" || arg1 == "-h") {
    d2d::io::ScriptRunner::printUsage(argv[0]);
    return 0;
  }

  d2d::io::ScriptRunner runner;
  if (!runner.runScriptFile(arg1)) {
    return 1;
  }
  return 0;
}
