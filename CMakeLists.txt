cmake_minimum_required(VERSION 3.21)
project(SGS VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Microsoft's compiler defaults to the shared CRT, which would require the
# Visual C++ redistributable on every users' machine. Link the runtime
# statically so the plugin is self-contained.
if(MSVC)
  set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

if(NOT XPLANE_SDK_ROOT)
  message(FATAL_ERROR "Set XPLANE_SDK_ROOT to the extracted X-Plane SDK directory")
endif()

# ---------------------------------------------------------------------------
# Pure C++ core: configuration parsing and geographic helpers.
# No X-Plane headers here so this part can be unit-tested on any machine.
# ---------------------------------------------------------------------------
add_library(sgs_core STATIC
  src/core/Geo.cpp
  src/core/IniFile.cpp
  src/core/Config.cpp
  src/core/Traffic.cpp
  src/core/Maneuver.cpp
)
target_include_directories(sgs_core PUBLIC src)
target_compile_features(sgs_core PUBLIC cxx_std_17)

# ---------------------------------------------------------------------------
# The X-Plane plugin itself.
# ---------------------------------------------------------------------------
add_library(SGS SHARED
  src/plugin_entry.cpp
  src/plugin/Logger.cpp
  src/plugin/Vehicle.cpp
  src/plugin/Panel.cpp
  src/plugin/SGSPlugin.cpp
)

target_link_libraries(SGS PRIVATE sgs_core)
target_include_directories(SGS PRIVATE
  src
  "${XPLANE_SDK_ROOT}/CHeaders/XPLM"
  "${XPLANE_SDK_ROOT}/CHeaders/Widgets"
)
target_compile_definitions(SGS PRIVATE
  XPLM303 XPLM301 XPLM300 XPLM210 XPLM200
  SGS_VERSION="${PROJECT_VERSION}"
)
set_target_properties(SGS PROPERTIES PREFIX "" SUFFIX ".xpl")

if(WIN32)
  # XPLM pulls in Windows headers. Prevent their min/max macros from replacing
  # calls such as std::min and std::max in portable C++ code.
  target_compile_definitions(SGS PRIVATE IBM=1 NOMINMAX WIN32_LEAN_AND_MEAN)
  target_link_libraries(SGS PRIVATE "${XPLANE_SDK_ROOT}/Libraries/Win/XPLM_64.lib" user32)
elseif(APPLE)
  target_compile_definitions(SGS PRIVATE APL=1)
  target_link_options(SGS PRIVATE "-F${XPLANE_SDK_ROOT}/Libraries/Mac" "-framework" "XPLM")
elseif(UNIX)
  target_compile_definitions(SGS PRIVATE LIN=1)
  # Keep the C++ runtime inside the plugin so older Linux distributions do not
  # need a matching libstdc++.
  target_link_options(SGS PRIVATE "-Wl,--unresolved-symbols=ignore-all"
                      "-static-libstdc++" "-static-libgcc")
endif()

if(MSVC)
  target_compile_options(sgs_core PRIVATE /W4 /EHsc /utf-8)
  target_compile_options(SGS PRIVATE /W4 /EHsc /utf-8)
else()
  target_compile_options(sgs_core PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(SGS PRIVATE -Wall -Wextra -Wpedantic)
endif()

# Make the placeholder assets available next to a locally built SGS.xpl so
# the plugin works without copying files by hand during development.
add_custom_command(TARGET SGS POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_directory
          "${CMAKE_SOURCE_DIR}/assets"
          "$<TARGET_FILE_DIR:SGS>/assets"
  COMMENT "Copying SGS assets next to the plugin"
)

include(CTest)
if(BUILD_TESTING)
  add_executable(sgs_core_tests tests/core_tests.cpp)
  target_link_libraries(sgs_core_tests PRIVATE sgs_core)
  target_compile_definitions(sgs_core_tests PRIVATE SGS_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  add_test(NAME sgs_core_tests COMMAND sgs_core_tests)
endif()
