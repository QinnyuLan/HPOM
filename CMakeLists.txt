cmake_minimum_required(VERSION 3.20)

project(HPOM VERSION 0.1.0 LANGUAGES CXX)

if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
endif()

option(HPOM_ENABLE_ONNXRUNTIME "Build ONNX Runtime policy support when headers/libs are available" ON)
option(HPOM_BUILD_SDK2_BRIDGE "Build the Unitree SDK2 bridge target" OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(Threads REQUIRED)

add_library(hpom_common
  src/common/deploy_profile.cpp
  src/common/realtime.cpp
  src/common/udp_socket.cpp
)
target_include_directories(hpom_common PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(hpom_common PUBLIC Threads::Threads)

if(APPLE)
  target_compile_definitions(hpom_common PUBLIC HPOM_PLATFORM_APPLE=1)
endif()

add_library(hpom_policy_engine
  src/policy/policy_engine.cpp
)
target_link_libraries(hpom_policy_engine PUBLIC hpom_common)

add_library(hpom_policy_runtime
  src/policy/policy_runtime.cpp
)
target_link_libraries(hpom_policy_runtime PUBLIC hpom_policy_engine)

if(HPOM_ENABLE_ONNXRUNTIME)
  set(_ort_roots
    "$ENV{ONNXRUNTIME_ROOT}"
    "${ONNXRUNTIME_ROOT}"
    "/opt/homebrew/opt/onnxruntime"
    "/usr/local/opt/onnxruntime"
    "/opt/onnxruntime"
  )
  foreach(_ort_root IN LISTS _ort_roots)
    if(_ort_root)
      list(APPEND CMAKE_PREFIX_PATH
        "${_ort_root}"
        "${_ort_root}/lib/cmake"
        "${_ort_root}/lib/cmake/onnxruntime"
      )
    endif()
  endforeach()

  find_package(onnxruntime CONFIG QUIET)

  if(TARGET onnxruntime::onnxruntime)
    target_compile_definitions(hpom_policy_engine PUBLIC HPOM_HAS_ONNXRUNTIME=1)
    target_link_libraries(hpom_policy_engine PRIVATE onnxruntime::onnxruntime)
    get_target_property(_onnxruntime_include_dirs onnxruntime::onnxruntime INTERFACE_INCLUDE_DIRECTORIES)
    message(STATUS "ONNX Runtime enabled via CMake package: ${_onnxruntime_include_dirs}")
  else()
    find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
      HINTS ${_ort_roots}
      PATH_SUFFIXES include/onnxruntime include
    )
    find_library(ONNXRUNTIME_LIBRARY onnxruntime
      HINTS ${_ort_roots}
      PATH_SUFFIXES lib lib64
    )
    if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIBRARY)
      target_compile_definitions(hpom_policy_engine PUBLIC HPOM_HAS_ONNXRUNTIME=1)
      target_include_directories(hpom_policy_engine PRIVATE ${ONNXRUNTIME_INCLUDE_DIR})
      target_link_libraries(hpom_policy_engine PRIVATE ${ONNXRUNTIME_LIBRARY})
      message(STATUS "ONNX Runtime enabled via manual discovery: ${ONNXRUNTIME_LIBRARY}")
    else()
      message(WARNING "ONNX Runtime not found; hpom-live will build with zero-action fallback only")
    endif()
  endif()
endif()

add_executable(hpom-live src/apps/hpom_live.cpp)
target_link_libraries(hpom-live PRIVATE hpom_policy_runtime)

add_executable(hpom-bench-model src/tools/bench_model.cpp)
target_link_libraries(hpom-bench-model PRIVATE hpom_policy_engine)

add_executable(hpom-bench-loop src/tools/bench_loop.cpp)
target_link_libraries(hpom-bench-loop PRIVATE hpom_common)

add_executable(hpom-smoke-live src/tools/smoke_live.cpp)
target_link_libraries(hpom-smoke-live PRIVATE hpom_common)

if(HPOM_BUILD_SDK2_BRIDGE)
  find_package(unitree_sdk2 REQUIRED)
  add_executable(hpom-sdk2-bridge src/sdk2_bridge/sdk2_bridge.cpp)
  target_link_libraries(hpom-sdk2-bridge PRIVATE hpom_common unitree_sdk2)
  target_compile_definitions(hpom-sdk2-bridge PRIVATE HPOM_ENABLE_UNITREE_SDK2=1)
endif()

install(TARGETS hpom-live hpom-bench-model hpom-bench-loop hpom-smoke-live
  RUNTIME DESTINATION bin
)
