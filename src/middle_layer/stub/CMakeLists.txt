# For building the external MAVLink C headers, check their github repo for instructions.

cmake_minimum_required(VERSION 3.16)

# Works standalone (cmake -S src/middle_layer/stub -B build) and as a
# subdirectory of the future project-wide CMakeLists.txt via add_subdirectory().
project(stub_fcu LANGUAGES CXX)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(STUB_IS_TOP_LEVEL ON)
else()
  set(STUB_IS_TOP_LEVEL OFF)
endif()

# Only set global language settings when building standalone; the
# project-wide CMakeLists should own these once it exists.
if(STUB_IS_TOP_LEVEL)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
endif()

# ---------------------------------------------------------------------------
# MAVLink (header-only) as an INTERFACE target
# ---------------------------------------------------------------------------
# Repo root is three levels up: stub -> middle_layer -> src -> <root>
get_filename_component(REPO_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)

set(MAVLINK_INCLUDE_DIR "${REPO_ROOT}/external/mavlink/install/include"
    CACHE PATH "Install prefix include dir of the built MAVLink C headers")
set(MAVLINK_DIALECT "common" CACHE STRING "MAVLink dialect (common, ardupilotmega, ...)")

# Only define the target once (the project-wide CMakeLists may define it too).
if(NOT TARGET MAVLink::mavlink)
  # Headers can land at <inc>/mavlink/<dialect>/mavlink.h or <inc>/<dialect>/mavlink.h
  # depending on how MAVLink was installed; detect which one you have.
  if(EXISTS "${MAVLINK_INCLUDE_DIR}/mavlink/${MAVLINK_DIALECT}/mavlink.h")
    set(_mavlink_header "mavlink/${MAVLINK_DIALECT}/mavlink.h")
  elseif(EXISTS "${MAVLINK_INCLUDE_DIR}/${MAVLINK_DIALECT}/mavlink.h")
    set(_mavlink_header "${MAVLINK_DIALECT}/mavlink.h")
  else()
    message(FATAL_ERROR
      "MAVLink '${MAVLINK_DIALECT}' headers not found under:\n"
      "  ${MAVLINK_INCLUDE_DIR}\n"
      "Expected mavlink/${MAVLINK_DIALECT}/mavlink.h or ${MAVLINK_DIALECT}/mavlink.h.\n"
      "Is the submodule initialised and built/installed? "
      "Override with -DMAVLINK_INCLUDE_DIR=<path>")
  endif()
  message(STATUS "MAVLink header: ${MAVLINK_INCLUDE_DIR}/${_mavlink_header}")

  add_library(mavlink INTERFACE)
  add_library(MAVLink::mavlink ALIAS mavlink)

  # SYSTEM silences warnings from the generated headers under -Wall/-Wextra
  target_include_directories(mavlink SYSTEM INTERFACE "${MAVLINK_INCLUDE_DIR}")
  target_compile_definitions(mavlink INTERFACE
    MAVLINK_DIALECT_NAME="${MAVLINK_DIALECT}"
    MAVLINK_HEADER="${_mavlink_header}")
endif()

# ---------------------------------------------------------------------------
# Stub FCU library
# ---------------------------------------------------------------------------
add_library(stub_fcu STATIC
  stub_fcu.cpp
)
add_library(auv::stub_fcu ALIAS stub_fcu)

# No separate include/ dir: stub_fcu.h sits next to the source, so consumers
# do  #include "stub_fcu.h"  after linking against this target.
target_include_directories(stub_fcu PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)

target_link_libraries(stub_fcu PUBLIC MAVLink::mavlink)
target_compile_features(stub_fcu PUBLIC cxx_std_20)

if(MSVC)
  target_compile_options(stub_fcu PRIVATE /W4)
else()
  target_compile_options(stub_fcu PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(main main.cpp)
target_link_libraries(main PRIVATE stub_fcu)


