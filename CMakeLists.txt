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
// FBW A32NX DigitalAltitudeReadout rolling drums: hundreds roll on [80, 100),
// thousands roll with hundreds at x9xx, ten-thousands roll with thousands at x99xx.
void altitude_major_digits(Scene& out, const Batch& ref, double sc, const Settings& set, double alt) {
  if (!set.show_alt || set.alt_len < .5) return;
  Batch D(ref.homography(), sc);
  D.set_finish(set.line_w, set.text_size);
  D.set_xform(groups(set).alt);
  const double a = std::abs(std::clamp(alt, -1500.0, 50000.0));
  const double left = (a + 20.0 >= 10000.0) ? 1043.0 : 1057.3;
  const double tens = pymod(a, 100.0);
  const double hPos = tens > 80.0 ? (tens - 80.0) / 20.0 : 0.0;
  const long long hundreds = static_cast<long long>(std::floor(a / 100.0)) % 10;
  const long long thousands = static_cast<long long>(std::floor(a / 1000.0)) % 10;
  const long long tenThousands = static_cast<long long>(std::floor(a / 10000.0)) % 10;
  const double tPos = hundreds == 9 ? hPos : 0.0;
  const double ttPos = (thousands == 9 && hundreds == 9) ? hPos : 0.0;
  const long long nextTT = ttPos > 0.0 ? (tenThousands + 1) % 10 : tenThousands;
  const long long nextT = tPos > 0.0 ? (thousands + 1) % 10 : thousands;
  constexpr double baseY = 524.5, stepY = 33.0;
  auto drawSlot = [&](double x, long long cur, double pos, bool showCur, bool showNext) {
    if (showCur) D.text(x, baseY + pos * stepY, fmt(\"%lld\", cur), 34, kMid, true);
    if (pos > 1e-4 && showNext)
      D.text(x, baseY + (pos - 1.0) * stepY, fmt(\"%lld\", (cur + 1) % 10), 34, kMid, true);
  };
  drawSlot(1100.5, hundreds, hPos, true, true);
  drawSlot(1081.5, thousands, tPos, thousands != 0 || tenThousands != 0,
           ((thousands + 1) % 10) != 0 || nextTT != 0);
  drawSlot(1062.5, tenThousands, ttPos, tenThousands != 0, ((tenThousands + 1) % 10) != 0);
  (void)nextT;
  Polyline win;
  for (const auto& q : {Vec2{left + 1.5, 492.9}, Vec2{1111.6, 492.9}, Vec2{1111.6, 528.1}, Vec2{left + 1.5, 528.1}})
    win.push_back(D.map(q.x, q.y));
  out.drum = std::make_pair(std::move(win), std::move(D));
}
}")
# CSN 13228 / 13250. Keep the VS transform on the shortened tape,
# but replace the drum and its separately animated frame in X-WIND.
string(REPLACE "constexpr double ALT_BOX[4] = {1057.3, 480.1, 1150.8, 540.9};"
               "constexpr double ALT_BOX[4] = {1057.3, 478.0, 1150.8, 543.0};" scene "${scene}")
string(REPLACE "B.line(Polyline{{1057.4, bot}, {1133.2, bot}}, w, true);"
               "B.line(Polyline{{set.alt_len < .5 ? 1056.0 : 1048.0, bot}, {set.alt_len < .5 ? 1148.0 : 1150.8, bot}}, w, true);" scene "${scene}")
string(REPLACE "B.line(Polyline{{1057.4, top}, {1133.2, top}}, w, true);"
               "B.line(Polyline{{set.alt_len < .5 ? 1056.0 : 1048.0, top}, {set.alt_len < .5 ? 1148.0 : 1150.8, top}}, w, true);" scene "${scene}")
string(REPLACE "if (pymod(v, 500LL) == 0 && top + 14 < y && y < bot - 6 && !(by0 - 12 < y && y < by1 + 18)) {"
               "if (set.sty_alt != \"airbus\" && pymod(v, 500LL) == 0 && top + 14 < y && y < bot - 6 && !(by0 - 12 < y && y < by1 + 18)) {" scene "${scene}")
string(REPLACE "B.line(Polyline{{ALT_LINE_X, top}, {ALT_LINE_X, bot}}, w, true);" [=[
    const double gap = set.alt_len < .5 ? 19. : 0.;
    B.line(Polyline{{ALT_LINE_X, top}, {ALT_LINE_X, TAPE_MID-gap}}, w, true);
    B.line(Polyline{{ALT_LINE_X, TAPE_MID+gap}, {ALT_LINE_X, bot}}, w, true);
]=] scene "${scene}")
string(REPLACE "const double a = std::abs(alt);" [=[
    const double a = std::abs(alt);
    if (set.alt_len < .5) {
      B.text(1102., TAPE_MID+10.5, fmt("%lld",pyround(alt/20.)*20),26,kMid,true);
      return drum;
    }
    if (alt < 0) {
      const double nx = (std::abs(alt) + 20.0 >= 10000.0 ? 1043.0 : 1057.3) - 13.0;
      for(int j=0;j<3;++j) B.text(nx, 494.0+j*24.0, std::wstring(1,L"NEG"[j]),22,kMid,true);
    }
]=] scene "${scene}")
string(REPLACE "B.text(1110.0, 522.0, (alt < 0 ? L\"-\" : L\"\") + fmt(\"%lld\", static_cast<long long>(std::floor(a / 100))), 34, kEnd,\n           true);"
               "" scene "${scene}")
string(REPLACE "d.rect = {{1114.6, 481.6}, {1149.3, 481.6}, {1149.3, 539.4}, {1114.6, 539.4}};"
               "d.rect = {{1114.6, 479.5}, {1149.3, 479.5}, {1149.3, 541.5}, {1114.6, 541.5}};" scene "${scene}")
string(REPLACE "d.digits.push_back({1132.0, 520.0 + (frac - j) * 27.0, fmt(\"%02lld\", pymod(base + 20LL * j, 100LL))});"
               "d.digits.push_back({1132.0, 516.5 + (frac - j) * 19.5, fmt(\"%02lld\", pymod(base + 20LL * j, 100LL))});" scene "${scene}")
string(REPLACE "for (const auto& dg : d->digits) D.text(dg.x, dg.y, dg.txt, 26, kMid, true);"
               "for (const auto& dg : d->digits) D.text(dg.x, dg.y, dg.txt, 18, kMid, true);" scene "${scene}")
string(REPLACE [=[(alt < 0 ? L"-" : L"") + fmt]=] "fmt" scene "${scene}")
string(REPLACE "B.set_xform(groups(set).alt);" [=[
  B.set_xform(groups(set).alt);
  if (set.alt_len < .5) {
    B.line(Polyline{{1056,TAPE_MID-19},{1148,TAPE_MID-19},{1148,TAPE_MID+19},{1056,TAPE_MID+19}},3,true,true);
    B.line(Polyline{{1148,TAPE_MID},{1160,TAPE_MID}},3,true);
    return;
  }
]=] scene "${scene}")
# CSN 13220 fig 004/007: double-bar 67 deg roll limit marks and solid beta target trapezoid.
string(REPLACE "const bool outer = set.sty_roll != \"airbus\" || std::abs(s.bank_deg) > 35.0;"
               "const bool a320_roll = set.sty_roll == \"airbus\" || set.sty_roll == \"airbus_beta\";\n  const bool outer = !a320_roll || std::abs(s.bank_deg) > 35.0;" scene "${scene}")
string(REPLACE "for (int i = 0; i < (outer ? 10 : 6); ++i) {  // the first six: 10, 20, 30 deg; then 45 and 67 deg"
               "for (int i = 0; i < (outer ? (a320_roll ? 8 : 10) : 6); ++i) {  // 10, 20, 30 deg; then 45 (and 67 below)" scene "${scene}")
string(REPLACE "B.line(Polyline{{t[0], t[1]}, {t[2], t[3]}}, w, true);\n  }"
               "B.line(Polyline{{t[0], t[1]}, {t[2], t[3]}}, w, true);\n  }\n  if (outer && a320_roll) {\n    for (int i : {8, 9}) {\n      const auto& t = kTicks[i];\n      const double lx = t[2] - t[0], ly = t[3] - t[1], len = std::hypot(lx, ly);\n      const double nx = -ly / len * 3.5, ny = lx / len * 3.5;\n      for (double sgn : {-1.0, 1.0})\n        B.line(Polyline{{t[0] + sgn * nx, t[1] + sgn * ny}, {t[2] + sgn * nx, t[3] + sgn * ny}}, w, true);\n    }\n  }" scene "${scene}")
string(REPLACE "B.line(Polyline{rot(629 + slip, 164.85), rot(621 + slip, 181), rot(659 + slip, 181.07), rot(651 + slip, 164.85)}, w,\n         true, true);"
               "if (set.sty_roll == \"airbus_beta\") B.fill(Polyline{rot(629 + slip, 164.85), rot(621 + slip, 181), rot(659 + slip, 181.07), rot(651 + slip, 164.85)}, true);\n  else B.line(Polyline{rot(629 + slip, 164.85), rot(621 + slip, 181), rot(659 + slip, 181.07), rot(651 + slip, 164.85)}, w, true, true);" scene "${scene}")
# CSN 13234 fig 004: omit floating thick zero bar; place descending V/S numeral above-left of tip.
string(REPLACE "B.fill({{1165, 508.5}, {1185, 508.5}, {1185, 512.5}, {1165, 512.5}}, true);\n  " "" scene "${scene}")
string(REPLACE "B.text(1197.0 + (vs > 0 ? 0 : -5), 518.0 + yo - sg * 14, txt, 22, kMid, true);"
               "B.text(vs > 0 ? 1197.0 : 1180.0, vs > 0 ? 504.0 + yo : 502.0 + yo, txt, 22, vs > 0 ? kMid : kEnd, true);" scene "${scene}")
# Leave clearance for three hundreds digits at FL100 and above.
string(REPLACE "{1057.3, 529.6}" "{std::abs(alt)+20.0>=10000.0?1043.0:1057.3, 529.6}" scene "${scene}")
string(REPLACE "{1057.3, 491.4}" "{std::abs(alt)+20.0>=10000.0?1043.0:1057.3, 491.4}" scene "${scene}")
string(REPLACE "{1113.1, 480.1}" "{1113.1, 478.0}" scene "${scene}")
string(REPLACE "{1150.8, 480.1}" "{1150.8, 478.0}" scene "${scene}")
string(REPLACE "{1150.8, 540.9}" "{1150.8, 543.0}" scene "${scene}")
string(REPLACE "{1113.1, 540.9}" "{1113.1, 543.0}" scene "${scene}")
# Keep Birdie's angular projection and runway clipping for the shorter cruise rungs.
set(rung "if (boeing) inner = 2.6, outer = 6.4;")
string(FIND "${scene}" "${rung}" rung_pos)
if(rung_pos EQUAL -1)
  message(FATAL_ERROR "Birdie pitch ladder changed. Review the compact rung dimensions.")
endif()
string(REPLACE "${rung}" "if (ls == \"compact_airbus\") inner = 2.0, outer = 3.35; else ${rung}" scene "${scene}")
string(REPLACE "!minimal && set.ladder_w == 1.0" "!minimal && ls != \"compact_airbus\" && set.ladder_w == 1.0" scene "${scene}")
# Reserve the fixed LOC strip only while its scale is displayed.
string(REPLACE "const std::string& ls = set.sty_ladder;" "std::string ls = set.sty_ladder;
    const bool loc_strip = ls.ends_with(\"_loc\");
    if (loc_strip) ls.resize(ls.size()-4);" scene "${scene}")
# Reserve the roll scale above the aircraft reference on shallow finals.
string(REPLACE "const double e = k * step;" "const double e = k * step;
      if (loc_strip && std::abs(fr.p.bank_deg) < 5 &&
          std::abs(BORE_Y - (fr.p.pitch_deg + e) * ONE_DEG - (ls == \"compact_airbus\" ? 786. : 820.)) < 54.) continue;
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
target_link_libraries(ToLissHUD PRIVATE symbols ocrad "${SDK_ROOT}/Libraries/Win/XPLM_64.lib" opengl32 gdi32 gdiplus shell32)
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
