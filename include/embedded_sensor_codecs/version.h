#pragma once

// Release number of embedded-sensor-codecs. A host configure fails when these
// macros disagree with project() in CMakeLists.txt, version in
// idf_component.yml or the newest heading in CHANGELOG.md.
//
// Every public header includes this one, so the C++23 check below covers
// them all.

#include <string_view>
#include <version>

#if !defined(__cpp_lib_expected) || __cpp_lib_expected < 202211L
#error "embedded-sensor-codecs needs C++23 std::expected (__cpp_lib_expected >= 202211L), for example GCC 13 or LLVM 17 libc++"
#endif

#define EMBEDDED_SENSOR_CODECS_VERSION_MAJOR 1
#define EMBEDDED_SENSOR_CODECS_VERSION_MINOR 0
#define EMBEDDED_SENSOR_CODECS_VERSION_PATCH 0
#define EMBEDDED_SENSOR_CODECS_VERSION_STRING "1.0.0"

namespace embedded_sensor_codecs {

inline constexpr int kVersionMajor = EMBEDDED_SENSOR_CODECS_VERSION_MAJOR;
inline constexpr int kVersionMinor = EMBEDDED_SENSOR_CODECS_VERSION_MINOR;
inline constexpr int kVersionPatch = EMBEDDED_SENSOR_CODECS_VERSION_PATCH;
inline constexpr std::string_view kVersion =
    EMBEDDED_SENSOR_CODECS_VERSION_STRING;

} // namespace embedded_sensor_codecs
