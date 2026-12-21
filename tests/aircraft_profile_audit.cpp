// SPDX-License-Identifier: GPL-3.0-only
#include "../aircraft_profile.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <chrono>

int wmain(int argc, wchar_t** argv) {
    namespace fs = std::filesystem;
    using enum port::AircraftProfile;
    const auto check = [](const fs::path& aircraft, const char* active, port::AircraftProfile expected) {
        const auto result = port::detectProfile(aircraft/"plugins"/"ToLissHUD", active);
        std::cout << result.source << '\n';
        if (result.profile != expected) throw std::runtime_error("wrong aircraft profile");
    };
    const auto root = fs::temp_directory_path() / (L"机型 HUD " +
        std::to_wstring(std::chrono::steady_clock::now().time_since_epoch().count()));
    if (!fs::create_directory(root)) return 1;
    const auto dir = root/"plugins"/"ToLissHUD";
    fs::create_directories(dir);
    std::ofstream(root/"A330_AI.acf").put(' ');
    check(root,"",ToLiss);
    std::ofstream(dir/"lr-a333.ini").put(' ');
    check(root,"",Laminar);
    std::ofstream(root/"A330-200.acf").put(' ');
    check(root,"A330.acf",Calibra);
    std::ofstream(root/"A330.acf").put(' ');
    check(root,"a330-200.ACF",Calibra);
    check(root,"A330.acf",Laminar);
    std::ofstream(root/"a320_StdDef.acf").put(' ');
    check(root,"a320_StdDef.acf",ToLiss);
    fs::remove(root/"A330-200.acf");
    fs::remove(dir/"lr-a333.ini");
    std::ofstream(dir/"calibra-a332.ini").put(' ');
    check(root,"A330.acf",Laminar);
    fs::remove(root/"A330.acf");
    check(root,"",ToLiss);
    fs::remove(root/"a320_StdDef.acf");
    check(root,"",Calibra);
    fs::remove_all(root);
    if (argc == 4) {
        check(argv[1],"",Calibra);
        check(argv[2],"",Laminar);
        check(argv[3],"",ToLiss);
    }
}
