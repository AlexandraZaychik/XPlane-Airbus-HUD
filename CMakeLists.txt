cmake_minimum_required(VERSION 3.20)
project(ToLissHUD VERSION 0.3 LANGUAGES CXX)
include(cmake/ocrad.cmake)
set(SDK_ROOT "E:/cxx_project/_lib/SDK" CACHE PATH "X-Plane SDK")
set(BIRDIE "${CMAKE_CURRENT_SOURCE_DIR}/third_party/birdie" CACHE PATH "Birdie source")
set(src "${BIRDIE}/src")
# Keep the stock rolling digits and tape. Adapt the Airbus window and ladder
# in a build-local copy so the upstream checkout remains untouched.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${src}/hud/scene.cpp")
file(READ "${src}/hud/scene.cpp" scene)
set(window "B.line(Polyline{{1113.1, 529.6},")
string(FIND "${scene}" "${window}" window_pos)
if(window_pos EQUAL -1)
  message(FATAL_ERROR "Birdie altitude window changed. Review the frame visibility hook.")
endif()
# Draw the window separately so only its opacity changes.
string(FIND "${scene}" "const double a = std::abs(alt);" window_end)
if(window_end LESS_EQUAL window_pos)
  message(FATAL_ERROR "Birdie altitude frame end not found")
endif()
math(EXPR window_len "${window_end} - ${window_pos}")
string(SUBSTRING "${scene}" ${window_pos} ${window_len} frame_code)
string(REPLACE "${frame_code}" "" scene "${scene}")
string(APPEND scene "
namespace birdie::hud {
void altitude_frame(Batch& B, const Settings& set, double alt) {
  B.set_xform(groups(set).alt);
  const double w = 3.0;
  ${frame_code}
}
}")
# CSN 13228 / 13250. Keep the VS transform on the shortened tape,
# but replace the drum and its separately animated frame in X-WIND.
string(REPLACE "B.line(Polyline{{ALT_LINE_X, top}, {ALT_LINE_X, bot}}, w, true);" [=[
    const double gap = set.alt_len < .5 ? 19. : 0.;
    B.line(Polyline{{ALT_LINE_X, top}, {ALT_LINE_X, TAPE_MID-gap}}, w, true);
    B.line(Polyline{{ALT_LINE_X, TAPE_MID+gap}, {ALT_LINE_X, bot}}, w, true);
]=] scene "${scene}")
string(REPLACE "const double a = std::abs(alt);" [=[
    const double a = std::abs(alt);
    if (set.alt_len < .5) {
      B.text(1102., TAPE_MID+10, fmt("%lld",pyround(alt/20.)*20),28,kMid,true);
      return drum;
    }
    if (alt < 0) {
      for(int j=0;j<3;++j) B.text(1068, TAPE_MID-6+j*11, std::wstring(1,L"NEG"[j]),12,kMid,true);
    }
]=] scene "${scene}")
string(REPLACE [=[(alt < 0 ? L"-" : L"") + fmt]=] "fmt" scene "${scene}")
string(REPLACE "B.set_xform(groups(set).alt);" [=[
  B.set_xform(groups(set).alt);
  if (set.alt_len < .5) {
    B.line(Polyline{{1056,TAPE_MID-19},{1148,TAPE_MID-19},{1148,TAPE_MID+19},{1056,TAPE_MID+19}},3,true,true);
    return;
  }
]=] scene "${scene}")
# Leave clearance for three hundreds digits at FL100 and above.
string(REPLACE "{1057.3, 529.6}" "{std::abs(alt)>=10000?1043.0:1057.3, 529.6}" scene "${scene}")
string(REPLACE "{1057.3, 491.4}" "{std::abs(alt)>=10000?1043.0:1057.3, 491.4}" scene "${scene}")
# Keep Birdie's angular projection and runway clipping for the shorter cruise rungs.
set(rung "if (boeing) inner = 2.6, outer = 6.4;")
string(FIND "${scene}" "${rung}" rung_pos)
if(rung_pos EQUAL -1)
  message(FATAL_ERROR "Birdie pitch ladder changed. Review the compact rung dimensions.")
endif()
string(REPLACE "${rung}" "if (ls == \"compact_airbus\") inner = 2.0, outer = 3.35; else ${rung}" scene "${scene}")
string(REPLACE "!minimal && set.ladder_w == 1.0" "!minimal && ls != \"compact_airbus\" && set.ladder_w == 1.0" scene "${scene}")
# Reserve the roll scale above the aircraft reference on shallow finals.
string(REPLACE "const double e = k * step;" "const double e = k * step;
      if (ls == \"compact_airbus\" && e > 0 && std::abs(fr.p.bank_deg) < 5 &&
          std::abs(BORE_Y - (fr.p.pitch_deg + e) * ONE_DEG - 164.) < 40.) continue;" scene "${scene}")
file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/hud_scene.cpp" CONTENT "${scene}" @ONLY)
add_library(symbols STATIC
  ${src}/core/model.cpp ${src}/core/geo.cpp ${src}/core/settings.cpp
  ${src}/core/camera.cpp ${src}/core/runway.cpp ${src}/core/border.cpp
  ${CMAKE_CURRENT_BINARY_DIR}/hud_scene.cpp ${src}/hud/terrain_draw.cpp
  ${src}/terrain/terrain_gpu.cpp ${src}/render/d2d.cpp)
set(hud_font "${CMAKE_CURRENT_SOURCE_DIR}/third_party/barlow/Barlow-Medium.ttf")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${hud_font}")
file(READ "${hud_font}" font_hex HEX)
string(REGEX REPLACE "(..)" "0x\\1," font_bytes "${font_hex}")
file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/hud_font.inc" CONTENT "@font_bytes@" @ONLY)
target_include_directories(symbols PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
target_include_directories(symbols PUBLIC "${src}" "${BIRDIE}/third_party")
target_compile_features(symbols PUBLIC cxx_std_20)
target_compile_definitions(symbols PUBLIC NOMINMAX WIN32_LEAN_AND_MEAN UNICODE _UNICODE)
target_compile_options(symbols PUBLIC /utf-8 /MP)
add_library(ToLissHUD MODULE plugin.cpp)
target_include_directories(ToLissHUD PRIVATE "${SDK_ROOT}/CHeaders/XPLM")
target_compile_definitions(ToLissHUD PRIVATE IBM=1 LIN=0 APL=0 XPLM200 XPLM210 XPLM300 XPLM301 XPLM303)
target_link_libraries(ToLissHUD PRIVATE symbols ocrad "${SDK_ROOT}/Libraries/Win/XPLM_64.lib" opengl32)
set_target_properties(ToLissHUD PROPERTIES OUTPUT_NAME win SUFFIX ".xpl")
add_executable(preview EXCLUDE_FROM_ALL preview.cpp)
target_link_libraries(preview PRIVATE symbols)

# Isolated read-only replay. The test executable supplies its own SDK datarefs.
add_executable(npa_audit EXCLUDE_FROM_ALL tests/npa_audit.cpp)
target_link_libraries(npa_audit PRIVATE symbols)
target_include_directories(npa_audit PRIVATE "${SDK_ROOT}/CHeaders/XPLM" "${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_definitions(npa_audit PRIVATE IBM=1 LIN=0 APL=0 XPLM200 XPLM210 XPLM300 XPLM301 XPLM303)
add_executable(nd_audit EXCLUDE_FROM_ALL tests/nd_audit.cpp)
target_include_directories(nd_audit PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(nd_audit PRIVATE symbols ocrad)
add_executable(nd_gl_audit EXCLUDE_FROM_ALL tests/nd_gl_audit.cpp)
target_include_directories(nd_gl_audit PRIVATE "${SDK_ROOT}/CHeaders/XPLM" "${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_definitions(nd_gl_audit PRIVATE IBM=1 LIN=0 APL=0 XPLM200 XPLM210 XPLM300 XPLM301 XPLM303)
target_link_libraries(nd_gl_audit PRIVATE symbols ocrad opengl32)

add_executable(aircraft_profile_audit EXCLUDE_FROM_ALL tests/aircraft_profile_audit.cpp)
target_compile_features(aircraft_profile_audit PRIVATE cxx_std_20)
target_compile_options(aircraft_profile_audit PRIVATE /utf-8)
