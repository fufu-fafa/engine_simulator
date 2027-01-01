cmake_minimum_required(VERSION 3.20)
project(v10sim LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

find_package(Threads REQUIRED)

# --- Physics core: no graphics, no platform code -----------------------------------------------
add_library(v10core STATIC
  src/core/gas.cpp src/core/gasnet.cpp src/core/cylinder.cpp src/core/thermal.cpp
  src/core/ecu.cpp src/core/engine.cpp src/core/acoustics.cpp)
target_include_directories(v10core PUBLIC src)
# The solver loops rely on vectorised sqrt and select; none of the core depends on NaN or signed-zero semantics.
target_compile_options(v10core PUBLIC -O3 -ffast-math -Wall -Wextra)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "arm64|aarch64")
  if(APPLE)
    target_compile_options(v10core PUBLIC -mcpu=apple-m1)
  endif()
else()
  target_compile_options(v10core PUBLIC -march=x86-64-v3)
endif()

# --- Procedural geometry: no graphics API either ------------------------------------------------
file(GLOB MESHOPT third_party/meshoptimizer/*.cpp)
add_library(v10geom STATIC src/geom/mesh.cpp src/geom/sdf.cpp src/geom/assembly.cpp src/geom/router.cpp src/geom/fittings.cpp
  src/geom/parts_block.cpp src/geom/parts_rotating.cpp src/geom/parts_intake.cpp src/geom/parts_exhaust.cpp src/geom/parts_systems.cpp
  src/geom/miata_block.cpp src/geom/miata_intake.cpp src/geom/miata_exhaust.cpp src/geom/miata_systems.cpp
  src/geom/v4r_block.cpp src/geom/v4r_rotating.cpp src/geom/v4r_exhaust.cpp src/geom/v4r_systems.cpp
  src/geom/bike.cpp src/geom/bike_intake.cpp
  src/geom/s1000rr_block.cpp src/geom/s1000rr_rotating.cpp src/geom/s1000rr_exhaust.cpp src/geom/s1000rr_systems.cpp
  src/geom/ca2006_block.cpp src/geom/ca2006_rotating.cpp src/geom/ca2006_intake.cpp src/geom/ca2006_exhaust.cpp src/geom/ca2006_systems.cpp ${MESHOPT})
target_include_directories(v10geom PUBLIC src)
target_link_libraries(v10geom PUBLIC v10core Threads::Threads)

# --- Rendering and application -------------------------------------------------------------------
find_package(SDL3 REQUIRED CONFIG)
find_package(OpenGL REQUIRED)
add_library(v10app STATIC src/render/renderer.cpp src/app/scene.cpp)
target_link_libraries(v10app PUBLIC v10geom SDL3::SDL3 OpenGL::GL)
add_library(imgui STATIC third_party/imgui/imgui.cpp third_party/imgui/imgui_draw.cpp third_party/imgui/imgui_tables.cpp third_party/imgui/imgui_widgets.cpp
  third_party/imgui/backends/imgui_impl_sdl3.cpp third_party/imgui/backends/imgui_impl_opengl3.cpp)
target_include_directories(imgui PUBLIC third_party/imgui)
target_link_libraries(imgui PUBLIC SDL3::SDL3 OpenGL::GL)
add_library(window STATIC src/app/simthread.cpp src/app/hud.cpp src/app/widgets.cpp)
target_link_libraries(window PUBLIC v10app imgui)
# One program for each machine, from the same source: SIM_CAR is a v10::Machine
add_executable(v10sim src/app/main.cpp)
target_compile_definitions(v10sim PRIVATE SIM_CAR=Lfa)
target_link_libraries(v10sim window)
add_executable(k24sim src/app/main.cpp)
target_compile_definitions(k24sim PRIVATE SIM_CAR=Miata)
target_link_libraries(k24sim window)
add_executable(v4rsim src/app/main.cpp)
target_compile_definitions(v4rsim PRIVATE SIM_CAR=V4r)
target_link_libraries(v4rsim window)
add_executable(s1000rrsim src/app/main.cpp)
target_compile_definitions(s1000rrsim PRIVATE SIM_CAR=S1000rr)
target_link_libraries(s1000rrsim window)
add_executable(ca2006sim src/app/main.cpp)
target_compile_definitions(ca2006sim PRIVATE SIM_CAR=Ca2006)
target_link_libraries(ca2006sim window)
add_executable(shot tools/shot.cpp)
target_link_libraries(shot v10app)

add_executable(test_geom tests/test_geom.cpp)
target_link_libraries(test_geom v10geom)
add_executable(test_gas tests/test_gas.cpp)
target_link_libraries(test_gas v10core)
add_executable(dyno tools/dyno.cpp)
target_link_libraries(dyno v10core Threads::Threads)
add_executable(calibrate tools/calibrate.cpp)
target_link_libraries(calibrate v10core Threads::Threads)
add_executable(fit tools/fit.cpp)
target_link_libraries(fit v10core Threads::Threads)

add_executable(match tools/match.cpp)
target_link_libraries(match v10core Threads::Threads)
add_executable(airmap tools/airmap.cpp)
target_link_libraries(airmap v10core Threads::Threads)
add_executable(wav tools/wav.cpp)
target_link_libraries(wav v10core)
add_executable(test_engine tests/test_engine.cpp)
target_link_libraries(test_engine v10core Threads::Threads)

add_executable(test_miata tests/test_miata.cpp)
target_link_libraries(test_miata v10core Threads::Threads)
add_executable(test_v4r tests/test_v4r.cpp)
target_link_libraries(test_v4r v10core Threads::Threads)
add_executable(test_s1000rr tests/test_s1000rr.cpp)
target_link_libraries(test_s1000rr v10core Threads::Threads)
add_executable(test_ca2006 tests/test_ca2006.cpp)
target_link_libraries(test_ca2006 v10core Threads::Threads)
add_executable(test_extremes tests/test_extremes.cpp)
target_link_libraries(test_extremes v10core Threads::Threads)
add_executable(test_match tests/test_match.cpp)
target_link_libraries(test_match v10core Threads::Threads)
add_executable(test_sound tests/test_sound.cpp)
target_link_libraries(test_sound v10core Threads::Threads)

enable_testing()
add_test(NAME gas COMMAND test_gas)
add_test(NAME engine COMMAND test_engine)
add_test(NAME miata COMMAND test_miata)
add_test(NAME v4r COMMAND test_v4r)
add_test(NAME s1000rr COMMAND test_s1000rr)
add_test(NAME ca2006 COMMAND test_ca2006)
# One machine at a time, so that ctest -j can run them side by side
foreach(car lfa miata v4r s1000rr ca2006)
  add_test(NAME geometry_${car} COMMAND test_geom ${car})
  add_test(NAME extremes_${car} COMMAND test_extremes ${car} cases)
  add_test(NAME swaps_${car} COMMAND test_extremes ${car} swaps)
  if(NOT car STREQUAL "ca2006")          # it raced with one exhaust only, and the headers made for that
    add_test(NAME match_${car} COMMAND test_match ${car})
  endif()
  add_test(NAME sound_${car} COMMAND test_sound ${car})
endforeach()
