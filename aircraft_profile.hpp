// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <filesystem>
#include <string_view>

namespace port {
enum class AircraftProfile { ToLiss, Calibra, Laminar };
struct ProfileSelection {
    AircraftProfile profile;
    const char* source;
};

inline ProfileSelection detectProfile(const std::filesystem::path& pluginDir,
                                      std::string_view activeAcf) {
    namespace fs = std::filesystem;
    using enum AircraftProfile;
    // <aircraft>/plugins/ToLissHUD/{64,win_x64}/win.xpl
    const auto root = pluginDir.parent_path().parent_path();
    const auto has = [](const fs::path& path) {
        std::error_code ec;
        return fs::is_regular_file(path, ec);
    };
    const bool a332 = has(root / "A330-200.acf");
    const bool a333 = has(root / "A330.acf");
    const bool a320 = has(root / "a320.acf") || has(root / "a320_StdDef.acf");
    // During aircraft changes the SDK may still report the previous aircraft.
    // Only use it to disambiguate models present in this plugin's own folder.
    if (a332 + a333 + a320 > 1) {
        const auto matches = [activeAcf](std::string_view name) {
            if (activeAcf.size() != name.size()) return false;
            for (size_t i = 0; i < name.size(); ++i) {
                char c = activeAcf[i];
                if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
                if (c != name[i]) return false;
            }
            return true;
        };
        if (a332 && matches("a330-200.acf")) return {Calibra,"active ACF"};
        if (a333 && matches("a330.acf")) return {Laminar,"active ACF"};
        if (a320 && (matches("a320.acf") || matches("a320_stddef.acf")))
            return {ToLiss,"active ACF"};
    } else {
        if (a332) return {Calibra,"A330-200.acf"};
        if (a333) return {Laminar,"A330.acf"};
        if (a320) return {ToLiss,"A320 ACF"};
    }
    if (has(pluginDir / "lr-a333.ini")) return {Laminar,"legacy lr-a333.ini"};
    if (has(pluginDir / "calibra-a332.ini")) return {Calibra,"legacy calibra-a332.ini"};
    return {ToLiss,"unknown or ambiguous aircraft, default"};
}
} // namespace port
