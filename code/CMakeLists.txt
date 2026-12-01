cmake_minimum_required(VERSION 3.16)
project(d2d_router LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(D2D_ENABLE_LPSOLVE "Enable lp_solve backend for Phase 3 grid MILP" ON)
option(D2D_ENABLE_OPENMP "Enable OpenMP parallelism across module pairs" ON)

# ---------------------------------------------------------------------------
# Locate MindOpt SDK (via MINDOPT_ROOT cache var, env var, MINDOPT_HOME, or /opt/mindopt)
# ---------------------------------------------------------------------------
set(MINDOPT_ROOT "" CACHE PATH "Path to MindOpt SDK root (containing include/ and lib/)")
set(_mindopt_hints)
if(MINDOPT_ROOT)
  list(APPEND _mindopt_hints "${MINDOPT_ROOT}" "${MINDOPT_ROOT}/linux64-x86")
endif()
if(DEFINED ENV{MINDOPT_ROOT} AND NOT "$ENV{MINDOPT_ROOT}" STREQUAL "")
  list(APPEND _mindopt_hints "$ENV{MINDOPT_ROOT}" "$ENV{MINDOPT_ROOT}/linux64-x86")
endif()
if(DEFINED ENV{MINDOPT_HOME} AND NOT "$ENV{MINDOPT_HOME}" STREQUAL "")
  list(APPEND _mindopt_hints "$ENV{MINDOPT_HOME}" "$ENV{MINDOPT_HOME}/linux64-x86")
endif()
list(APPEND _mindopt_hints "/opt/mindopt" "/opt/mindopt/linux64-x86")

find_path(MINDOPT_INCLUDE_DIR
  NAMES MindoptCpp.h
  HINTS ${_mindopt_hints}
  PATH_SUFFIXES include
  REQUIRED
)

find_library(MINDOPT_C_LIB
  NAMES mindopt
  HINTS ${_mindopt_hints}
  PATH_SUFFIXES lib
  REQUIRED
)

find_library(MINDOPT_CPP_LIB
  NAMES mindoptcpp_g++5.2 mindoptcpp mindoptcpp_g++4.8
  HINTS ${_mindopt_hints}
  PATH_SUFFIXES lib
  REQUIRED
)

get_filename_component(MINDOPT_LIB_DIR "${MINDOPT_C_LIB}" DIRECTORY)
message(STATUS "Found MindOpt include: ${MINDOPT_INCLUDE_DIR}")
message(STATUS "Found MindOpt libs:    ${MINDOPT_CPP_LIB}; ${MINDOPT_C_LIB}")

# ---------------------------------------------------------------------------
# Locate yaml-cpp
# ---------------------------------------------------------------------------
find_package(yaml-cpp QUIET)
if(TARGET yaml-cpp::yaml-cpp)
  set(D2D_YAML_TARGET yaml-cpp::yaml-cpp)
elseif(TARGET yaml-cpp)
  set(D2D_YAML_TARGET yaml-cpp)
else()
  find_path(YAML_CPP_INCLUDE_DIR NAMES yaml-cpp/yaml.h REQUIRED)
  find_library(YAML_CPP_LIBRARY NAMES yaml-cpp REQUIRED)
  add_library(d2d_yaml_cpp INTERFACE)
  target_include_directories(d2d_yaml_cpp INTERFACE "${YAML_CPP_INCLUDE_DIR}")
  target_link_libraries(d2d_yaml_cpp INTERFACE "${YAML_CPP_LIBRARY}")
  set(D2D_YAML_TARGET d2d_yaml_cpp)
endif()

# ---------------------------------------------------------------------------
# Optional lp_solve backend for Phase 3 grid MILP
# ---------------------------------------------------------------------------
set(D2D_LPSOLVE_LIBS)
set(D2D_LPSOLVE_INCLUDE_DIR)
if(D2D_ENABLE_LPSOLVE)
  find_path(LPSOLVE_INCLUDE_DIR
    NAMES lp_lib.h
    PATH_SUFFIXES lpsolve
    REQUIRED
  )
  find_library(LPSOLVE_LIBRARY
    NAMES lpsolve55
    REQUIRED
  )
  find_library(COLAMD_LIBRARY NAMES colamd)
  set(D2D_LPSOLVE_INCLUDE_DIR "${LPSOLVE_INCLUDE_DIR}")
  list(APPEND D2D_LPSOLVE_LIBS "${LPSOLVE_LIBRARY}")
  if(COLAMD_LIBRARY)
    list(APPEND D2D_LPSOLVE_LIBS "${COLAMD_LIBRARY}")
  endif()
  message(STATUS "Enabled lp_solve backend: ${LPSOLVE_LIBRARY} (${LPSOLVE_INCLUDE_DIR})")
endif()

# ---------------------------------------------------------------------------
# Optional OpenMP
# ---------------------------------------------------------------------------
if(D2D_ENABLE_OPENMP)
  find_package(OpenMP QUIET)
endif()

find_package(Threads REQUIRED)

# ---------------------------------------------------------------------------
# Native physical database library
# ---------------------------------------------------------------------------
add_library(d2d_native_db STATIC
  src/native_db/native_db.cpp
)
target_include_directories(d2d_native_db PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/src"
)

# ---------------------------------------------------------------------------
# Routing engine library (model + prep + 3-phase alg + router facade)
# ---------------------------------------------------------------------------
add_library(d2d_engine STATIC
  src/engine/model/chiplet.cpp
  src/engine/model/module.cpp
  src/engine/model/pin.cpp
  src/engine/model/track.cpp
  src/engine/model/util.cpp
  src/engine/prep/chiplet_builder.cpp
  src/engine/prep/track_manager.cpp
  src/engine/alg/SimpleDatabase.cpp
  src/engine/alg/Heuristics.cpp
  src/engine/alg/ILPSolver.cpp
  src/engine/alg/ConstraintChecker.cpp
  src/engine/alg/CoordinateSolver.cpp
  src/engine/alg/GridMilpDetailedRouter.cpp
  src/engine/alg/SegmentGenerator.cpp
  src/engine/alg/RoutingEngine.cpp
  src/engine/router.cpp
)
target_include_directories(d2d_engine PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/src"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/engine/alg"
  "${MINDOPT_INCLUDE_DIR}"
)
if(D2D_ENABLE_LPSOLVE)
  target_compile_definitions(d2d_engine PRIVATE CGR_ENABLE_LPSOLVE)
  target_include_directories(d2d_engine PRIVATE "${D2D_LPSOLVE_INCLUDE_DIR}")
endif()
target_link_libraries(d2d_engine PUBLIC
  d2d_native_db
  "${MINDOPT_CPP_LIB}"
  "${MINDOPT_C_LIB}"
  ${D2D_LPSOLVE_LIBS}
  Threads::Threads
  dl
  rt
  m
)
if(D2D_ENABLE_OPENMP AND OpenMP_CXX_FOUND)
  target_link_libraries(d2d_engine PUBLIC OpenMP::OpenMP_CXX)
endif()

# ---------------------------------------------------------------------------
# Native LEF/DEF/YAML/Script I/O library
# ---------------------------------------------------------------------------
add_library(d2d_io STATIC
  src/io/lef_parser.cpp
  src/io/def_io.cpp
  src/io/yaml_loader.cpp
  src/io/script_runner.cpp
)
target_include_directories(d2d_io PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/src"
)
target_link_libraries(d2d_io PUBLIC
  d2d_native_db
  d2d_engine
  ${D2D_YAML_TARGET}
)

# ---------------------------------------------------------------------------
# Standalone CLI executable: d2d_router
# ---------------------------------------------------------------------------
add_executable(d2d_router
  src/app/main.cpp
)
target_compile_definitions(d2d_router PRIVATE
  MINDOPT_DEFAULT_LIB_DIR="${MINDOPT_LIB_DIR}"
)
target_link_libraries(d2d_router PRIVATE
  d2d_io
  d2d_engine
  d2d_native_db
)
set_target_properties(d2d_router PROPERTIES
  BUILD_RPATH "${MINDOPT_LIB_DIR}"
  INSTALL_RPATH "${MINDOPT_LIB_DIR}"
)
