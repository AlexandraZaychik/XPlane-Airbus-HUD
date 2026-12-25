#include "model.hpp"

#include <windows.h>
#include <algorithm>
#include <charconv>
#include <array>
#include <fstream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace {
namespace fs = std::filesystem;
using File = std::optional<std::string>;

const fs::path acfPath = L"A330-200.acf";

const std::array a330Assets = {
    L"objects/CalibraHUD.obj", L"objects/CalibraHUDGlass.obj",
    L"objects/CalibraHUD.png", L"objects/CalibraHUD_LIT.png",
};
const std::array a320Assets = {
    L"objects/ToLissHUD.obj", L"objects/ToLissHUDGlass.obj",
    L"objects/ToLissHUD.png", L"objects/ToLissHUD_LIT.png",
};
constexpr std::array a330AttachmentNames = {"CalibraHUD.obj", "CalibraHUDGlass.obj"};
constexpr std::array a320AttachmentNames = {"ToLissHUD.obj", "ToLissHUDGlass.obj"};
constexpr std::array a320TemplateNames = {"panels_main.obj", "GlassInterior.obj"};

std::string_view resource(unsigned id) {
    const auto entry = FindResourceW(nullptr, MAKEINTRESOURCEW(id), RT_RCDATA);
    const auto data = static_cast<const char*>(LockResource(LoadResource(nullptr, entry)));
    if (!data) throw std::runtime_error("HUD resource");
    return {data, SizeofResource(nullptr, entry)};
}

// Keep original resources for exact matching of older installations.
std::string unifiedBindings(std::string text) {
    constexpr std::string_view oldName = "CalibraHUD/";
    for (size_t pos = 0; (pos = text.find(oldName, pos)) != text.npos; )
        text.replace(pos, oldName.size(), "ToLissHUD/");
    return text;
}

std::string assetData(size_t i, bool a320) {
    if (a320) return std::string(resource((i < 2 ? 111 : 103) + static_cast<unsigned>(i)));
    return std::string(resource((i < 2 ? 107 : 103) + static_cast<unsigned>(i)));
}

constexpr std::string_view v2Arm =
    "ANIM_trans -0.3498581 0.9146750 -3.6828595 -0.3498581 0.9146750 -3.6828595";

std::string stripSpecular(std::string_view data) {
    std::string out(data);
    for (std::string_view specular : {"GLOBAL_specular 0.65\n", "GLOBAL_specular 0.45\n"}) {
        if (const auto pos = out.find(specular); pos != out.npos) out.erase(pos, specular.size());
    }
    return out;
}

std::string replaceSpecular(std::string_view data, std::string_view from, std::string_view to) {
    std::string out(data);
    if (const auto pos = out.find(from); pos != out.npos) out.replace(pos, from.size(), to);
    return out;
}

// Reconstruct the exact v2 payload without shipping a second copy of the mesh.
bool matchesV2(size_t i, std::string_view data) {
    if (i >= 2) return false;
    auto mesh = assetData(i, false);
    auto replace = [&](std::string_view from, std::string_view to) {
        auto pos = mesh.find(from);
        if (pos == mesh.npos) return false;
        mesh.replace(pos,from.size(),to);
        return true;
    };
    if (!replace(resource(110),v2Arm)) return false;
    if (i==0) {
        if (!replace("ANIM_trans 0.0332800 -1.3794000 7.6338000 0.0332800 -1.3794000 7.6338000",
                     "ANIM_trans 0.0702800 -1.3934000 7.6068000 0.0702800 -1.3934000 7.6068000")) return false;
    } else if (!replace("GLOBAL_specular 0.65\n","") || !replace("# A330 pane v3","# A330 pane v2")) return false;
    return mesh == data;
}

bool knownAsset(size_t i, std::string_view data, bool a320) {
    const auto current = assetData(i, a320);
    if (data == current) return true;
    if (i == 1 && (data == stripSpecular(current) ||
                   data == replaceSpecular(current, "GLOBAL_specular 0.65\n", "GLOBAL_specular 0.45\n"))) return true;
    if (i == 2 && (data == resource(113) || data == resource(114))) return true;
    if (a320) return false;
    const auto old = resource(103 + static_cast<unsigned>(i));
    return data == old || (i < 2 && data == unifiedBindings(std::string(old))) || matchesV2(i,data);
}

void checkAsset(size_t i, const fs::path& path, const File& current, bool a320, bool chinese) {
    if (!current || knownAsset(i, *current, a320)) return;
    throw std::wstring(chinese ?
        L"HUD 模型或贴图与安装器提供的版本不匹配，已保留现有文件。\n" :
        L"The HUD model or texture does not match a version supplied by the installer. The existing file was kept.\n") +
        path.wstring();
}

std::string textResource(unsigned id) {
    std::string text(resource(id));
    std::erase(text, '\r');
    return text;
}

std::string_view lineAt(std::string_view text, size_t start) {
    auto line = text.substr(start, text.find('\n', start) - start);
    if (line.ends_with('\r')) line.remove_suffix(1);
    return line;
}

std::string_view lineEnding(std::string_view text) {
    const auto end = text.find('\n');
    return end != std::string_view::npos && end > 0 && text[end - 1] == '\r' ? "\r\n" : "\n";
}

void addLines(std::string& dest, std::string_view lines, std::string_view eol) {
    while (!lines.empty()) {
        const auto line = lineAt(lines, 0);
        dest.append(line).append(eol);
        const auto end = lines.find('\n');
        if (end == std::string_view::npos) break;
        lines.remove_prefix(end + 1);
    }
}

void check(bool ok, bool chinese) {
    if (!ok) throw std::wstring(chinese ?
        L"挂载表、座舱网格或 HUD 文件不匹配。为保留其他修改，已停止操作。" :
        L"Attachment, cockpit mesh or HUD file conflict. No changes made.");
}

std::string attachmentBlock(int first, std::string_view eol, bool legacy=false) {
    std::string block;
    const auto storage = textResource(101);
    const std::string_view templates(storage);
    const auto split = templates.find("\n\n");
    const std::array fields = {templates.substr(0, split), templates.substr(split + 2)};
    for (size_t i = 0; i < fields.size(); ++i) {
        const auto prefix = "P _obja/" + std::to_string(first + i) + "/";
        std::istringstream rows{std::string(fields[i])};
        for (std::string row; std::getline(rows, row);) {
            if (legacy && i==1 && row=="_obj_flags 32771") row="_obj_flags 8195";
            block.append(prefix).append(row).append(eol);
        }
    }
    return block;
}

std::string a320AttachmentBlock(const std::array<std::vector<std::string>, 2>& templates,
                                const std::array<int, 2>& sourceIds, int first,
                                std::string_view eol, bool chinese) {
    constexpr std::string_view prefix = "P _obja/";
    constexpr std::string_view fileKey = "/_v10_att_file_stl ";
    std::string block;
    for (size_t i = 0; i < 2; ++i) {
        check(sourceIds[i] >= 0 && templates[i].size() == 14, chinese);
        const auto oldPrefix = std::string(prefix) + std::to_string(sourceIds[i]) + "/";
        const auto newPrefix = std::string(prefix) + std::to_string(first + i) + "/";
        for (auto row : templates[i]) {
            check(row.starts_with(oldPrefix), chinese);
            row.replace(0, oldPrefix.size(), newPrefix);
            const auto key = row.find(fileKey);
            if (key != std::string::npos) {
                row.replace(key + fileKey.size(), std::string::npos, a320AttachmentNames[i]);
            }
            block.append(row).append(eol);
        }
    }
    return block;
}

struct Aircraft {
    fs::path cockpit;
    bool installed = false;
};

Aircraft patchAcf(std::string& text, bool a320, bool remove, bool chinese) {
    Aircraft result;
    constexpr std::string_view field = "P _obja/count ";
    constexpr std::string_view prefix = "P _obja/";
    constexpr std::string_view file = "/_v10_att_file_stl ";
    const auto& attachmentNames = a320 ? a320AttachmentNames : a330AttachmentNames;
    const wchar_t* cockpitName = a320 ? L"cockpit_INN.obj" : L"A330_cockpit.obj";
    const auto pos = text.find(field);
    check(pos != text.npos && text.find(field, pos + 1) == text.npos, chinese);
    auto value = lineAt(text, pos).substr(field.size());
    int count = 0;
    auto parsed = std::from_chars(value.data(), value.data()+value.size(), count);
    check(parsed.ec == std::errc{} && parsed.ptr == value.data()+value.size() &&
          count > 0 && count < 100000, chinese);
    std::vector<bool> seen(count);
    std::array<int,2> hud{-1,-1}, sourceIds{-1,-1};
    std::array<std::vector<std::string>, 2> templates;
    std::string clean;
    const auto eol = lineEnding(text);
    // Discover mounts before renumbering any entries.
    auto visit = [&](auto process) {
        for (size_t at = 0; at < text.size();) {
            auto line = lineAt(text, at);
            auto end = text.find('\n', at);
            auto next = end == text.npos ? text.size() : end + 1;
            int id = -1;
            if (line.starts_with(prefix) && at != pos) {
                auto key = line.substr(prefix.size());
                auto r = std::from_chars(key.data(), key.data()+key.size(), id);
                check(r.ec == std::errc{} && id >= 0 && id < count &&
                      r.ptr != key.data()+key.size() && *r.ptr == '/', chinese);
            }
            process(at, next, line, id);
            at = next;
        }
    };
    visit([&](size_t, size_t, std::string_view line, int id) {
        if (id < 0) return;
        auto key = line.substr(line.find('/', prefix.size()));
        if (!key.starts_with(file)) return;
        check(!seen[id], chinese);
        seen[id] = true;
        auto name = key.substr(file.size());
        for (int i = 0; i < 2; ++i) {
            if (name == attachmentNames[i]) {
                check(hud[i] == -1, chinese);
                hud[i] = id;
            }
            if (a320 && name == a320TemplateNames[i]) {
                check(sourceIds[i] == -1, chinese);
                sourceIds[i] = id;
            }
        }
        fs::path path = fs::u8path(name.begin(), name.end());
        if (_wcsicmp(path.filename().c_str(), cockpitName) == 0) {
            check(result.cockpit.empty() && !path.has_root_path(), chinese);
            if (a320) {
                result.cockpit = (fs::path(L"objects") / path).lexically_normal();
                check(!result.cockpit.empty() && *result.cockpit.begin() != L"..", chinese);
            } else {
                check(std::find(path.begin(), path.end(), fs::path("..")) == path.end(), chinese);
                result.cockpit = L"objects" / path;
            }
        }
    });
    if (a320) {
        visit([&](size_t, size_t, std::string_view line, int id) {
            if (id < 0) return;
            for (int i = 0; i < 2; ++i) {
                if (id == sourceIds[i]) templates[i].emplace_back(line);
            }
        });
    }
    check(!result.cockpit.empty() && std::count(seen.begin(), seen.end(), true) == count, chinese);
    result.installed = hud[0] >= 0 || hud[1] >= 0;
    if (!result.installed) {
        if (!remove) {
            const auto block = a320 ? a320AttachmentBlock(templates, sourceIds, count, eol, chinese)
                                    : attachmentBlock(count, eol);
            text.replace(pos, field.size()+value.size(),
                block + std::string(field) + std::to_string(count+2));
        }
        return result;
    }
    check(hud[0] >= 0 && hud[1] == hud[0]+1, chinese);
    std::string owned;
    visit([&](size_t at, size_t next, std::string_view line, int id) {
        if (id == hud[0] || id == hud[1]) owned.append(text, at, next-at);
        else if (at == pos) clean.append(field).append(std::to_string(count-2))
            .append(text, at+line.size(), next-at-line.size());
        else if (id > hud[1]) {
            auto slash = line.find('/', prefix.size());
            clean.append(prefix).append(std::to_string(id-2)).append(text, at+slash, next-at-slash);
        } else clean.append(text, at, next-at);
    });
    const auto desired = a320 ? a320AttachmentBlock(templates, sourceIds, hud[0], eol, chinese)
                              : attachmentBlock(hud[0], eol);
    if (owned != desired) {
        check(!a320 && owned == attachmentBlock(hud[0], eol, true), chinese);
        if (!remove) {
            const auto oldFlags = "P _obja/" + std::to_string(hud[1]) + "/_obj_flags 8195";
            const auto offset = text.find(oldFlags);
            check(offset != text.npos, chinese);
            text.replace(offset+oldFlags.size()-4,4,"32771");
        }
    }
    if (remove) text.swap(clean);
    return result;
}

void patchCockpit(std::string& text, bool a320, bool installed, bool remove, bool chinese) {
    const std::string_view marker = a320 ? "# ToLissHUD" : "# CalibraHUD";
    check((text.find(marker) != text.npos) == installed, chinese);
    if (!installed) check(text.find("CalibraHUD/") == text.npos && text.find("ToLissHUD/") == text.npos, chinese);
    if (!installed && remove) return;
    int actualVertices = 0, actualIndices = 0;
    const auto eol = lineEnding(text);
    size_t countsAt = std::string::npos, firstIndex = std::string::npos, indexEnd = 0;
    for (size_t pos = 0; pos < text.size();) {
        const auto line = lineAt(text, pos);
        const auto newline = text.find('\n', pos);
        const auto next = newline == std::string::npos ? text.size() : newline + 1;
        if (line.starts_with("POINT_COUNTS")) {
            check(countsAt == text.npos, chinese);
            countsAt = pos;
        }
        if (line.starts_with("VT ") || line.starts_with("VT\t")) {
            check(firstIndex == text.npos, chinese);
            ++actualVertices;
        }
        if (line.starts_with("IDX ") || line.starts_with("IDX\t") ||
            line.starts_with("IDX10 ") || line.starts_with("IDX10\t")) {
            if (firstIndex == std::string::npos) firstIndex = pos;
            actualIndices += line.starts_with("IDX10") ? 10 : 1;
            indexEnd = next;
        }
        pos = next;
    }
    std::string keyword;
    int vertices = 0, lines = 0, lights = 0, indices = 0;
    if (countsAt == std::string::npos || firstIndex == std::string::npos ||
        !(std::istringstream(std::string(lineAt(text, countsAt))) >>
          keyword >> vertices >> lines >> lights >> indices)) {
        check(false, chinese);
    }
    check(keyword == "POINT_COUNTS" && countsAt < firstIndex && vertices == actualVertices &&
          indices == actualIndices && indexEnd < text.size(), chinese);

    struct MeshPatch {
        std::string newVertices;
        ptrdiff_t addedVertices = 0;
        std::vector<int> extraIndices;
        std::string newIndices;
        std::string previousCommands;
        std::string updatedCommands;
        std::string matchedCommands;
        size_t cmdPos = std::string::npos;
        int baseVertices = 0;
        int baseIndices = 0;
    };
    const auto buildPatch = [&](unsigned resourceId) {
        MeshPatch p;
        const auto storage = textResource(resourceId);
        const std::string_view mesh(storage);
        const auto vertexEnd = mesh.find("\n\n");
        const auto indexStart = vertexEnd + 2;
        const auto commandStart = mesh.find("\n\n", indexStart) + 2;
        const auto vertexRows = mesh.substr(0, vertexEnd + 1);
        addLines(p.newVertices, vertexRows, eol);
        p.addedVertices = std::count(vertexRows.begin(), vertexRows.end(), '\n');

        std::istringstream numbers{std::string(mesh.substr(indexStart, commandStart - indexStart - 2))};
        for (int index; numbers >> index;) p.extraIndices.push_back(index);
        p.baseVertices = vertices;
        p.baseIndices = indices;
        if (installed) {
            if (p.baseVertices < p.addedVertices || p.baseIndices < static_cast<int>(p.extraIndices.size())) {
                return p;
            }
            p.baseVertices -= static_cast<int>(p.addedVertices);
            p.baseIndices -= static_cast<int>(p.extraIndices.size());
        }
        for (auto& index : p.extraIndices) index += p.baseVertices;
        if (text[indexEnd - 1] != '\n') p.newIndices.append(eol);
        for (size_t i = 0; i < p.extraIndices.size();) {
            const size_t count = p.extraIndices.size() - i >= 10 ? 10 : 1;
            p.newIndices += count == 10 ? "IDX10" : "IDX";
            for (size_t j = 0; j < count; ++j) p.newIndices += " " + std::to_string(p.extraIndices[i++]);
            p.newIndices.append(eol);
        }

        std::string commands(eol);
        std::istringstream commandRows{std::string(mesh.substr(commandStart))};
        for (std::string row; std::getline(commandRows, row);) {
            if (row.starts_with("TRIS ")) {
                const auto end = row.find(' ', 5);
                row.replace(5, end - 5, std::to_string(p.baseIndices + std::stoi(row.substr(5, end - 5))));
            }
            commands.append(row).append(eol);
        }
        p.previousCommands = unifiedBindings(commands);
        p.updatedCommands = p.previousCommands;
        if (a320) {
            auto replaceOnce = [&](std::string_view from, std::string_view to) {
                const auto at = p.updatedCommands.find(from);
                check(at != std::string::npos, chinese);
                p.updatedCommands.replace(at, from.size(), to);
            };
            const std::string sep(eol);
            replaceOnce(sep + "# CalibraHUD" + sep + "ANIM_begin" + sep +
                        "ANIM_trans 0.0121920 0.3230880 5.9283600 0.0121920 0.3230880 5.9283600" + sep,
                        sep + "# ToLissHUD" + sep);
            replaceOnce("ANIM_trans -0.4862920 0.5076620 -4.0180725 -0.4862920 0.5076620 -4.0180725",
                        "ANIM_trans -0.5180000 0.3750000 -4.4100000 -0.5180000 0.3750000 -4.4100000");
            const auto tail = "ATTR_draw_enable" + sep + "ANIM_end" + sep;
            check(p.updatedCommands.ends_with(tail), chinese);
            p.updatedCommands.resize(p.updatedCommands.size() - (sep.size() + 8));
        } else {
            const auto arm = p.updatedCommands.find("ANIM_trans -0.3498581 ");
            check(arm != std::string::npos, chinese);
            p.updatedCommands.replace(arm, p.updatedCommands.find_first_of("\r\n", arm) - arm, resource(110));
        }
        if (installed) {
            p.matchedCommands = commands;
            if (a320) {
                p.matchedCommands = p.updatedCommands;
            } else {
                const auto arm = p.previousCommands.find("ANIM_trans -0.3498581 ");
                check(arm != std::string::npos, chinese);
                auto v2Commands = p.previousCommands;
                v2Commands.replace(arm, v2Commands.find_first_of("\r\n", arm) - arm, v2Arm);
                if (text.find(p.updatedCommands) != text.npos) p.matchedCommands = p.updatedCommands;
                else if (text.find(v2Commands) != text.npos) p.matchedCommands = v2Commands;
                else if (text.find(p.previousCommands) != text.npos) p.matchedCommands = p.previousCommands;
            }
            const auto cmd = text.find(p.matchedCommands);
            if (firstIndex >= p.newVertices.size() && indexEnd >= p.newIndices.size() &&
                text.compare(firstIndex - p.newVertices.size(), p.newVertices.size(), p.newVertices) == 0 &&
                text.compare(indexEnd - p.newIndices.size(), p.newIndices.size(), p.newIndices) == 0 &&
                cmd != text.npos && cmd >= indexEnd && text.find(p.matchedCommands, cmd + 1) == text.npos) {
                p.cmdPos = cmd;
            }
        }
        return p;
    };

    const auto original = std::string(lineAt(text, countsAt));
    const std::string header = a320 ? "# ToLissHUD counts " : "# CalibraHUD counts ";
    if (installed) {
        bool legacyMesh = false;
        auto active = buildPatch(102);
        if (active.cmdPos == text.npos) {
            active = buildPatch(115);
            legacyMesh = true;
        }
        check(active.cmdPos != text.npos, chinese);
        auto saved = text.find(header);
        std::string restored = "POINT_COUNTS " + std::to_string(active.baseVertices) + " " +
            std::to_string(lines) + " " + std::to_string(lights) + " " + std::to_string(active.baseIndices);
        size_t length = original.size();
        if (saved != text.npos) {
            check(saved == countsAt + length + eol.size(), chinese);
            auto row = lineAt(text, saved);
            restored = row.substr(std::string_view(header).size());
            int v, l, t, n;
            std::istringstream input(restored);
            check((input >> keyword >> v >> l >> t >> n) && keyword == "POINT_COUNTS" &&
                  v == active.baseVertices && l == lines && t == lights && n == active.baseIndices, chinese);
            length += eol.size() + row.size();
        }
        if (!remove && !legacyMesh) {
            text.replace(active.cmdPos, active.matchedCommands.size(), active.updatedCommands);
            return;
        }
        text.erase(active.cmdPos, active.matchedCommands.size());
        text.erase(indexEnd - active.newIndices.size(), active.newIndices.size());
        text.erase(firstIndex - active.newVertices.size(), active.newVertices.size());
        text.replace(countsAt, length, restored);
        check(text.find(marker) == text.npos && text.find("CalibraHUD/") == text.npos &&
              text.find("ToLissHUD/") == text.npos, chinese);
        if (remove) return;
        // Re-apply the new mesh cleanly when upgrading from resource 115.
        patchCockpit(text, a320, false, false, chinese);
        return;
    }
    const auto fresh = buildPatch(102);
    text.append(fresh.updatedCommands);
    text.insert(indexEnd, fresh.newIndices);
    text.insert(firstIndex, fresh.newVertices);
    text.replace(countsAt, original.size(),
        "POINT_COUNTS " + std::to_string(vertices + fresh.addedVertices) + " " + std::to_string(lines) +
        " " + std::to_string(lights) + " " + std::to_string(indices + fresh.extraIndices.size()) +
        std::string(eol) + header + original);
}

File read(const fs::path& path, bool chinese, bool required = false) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in && !required && !fs::exists(path)) return std::nullopt;
    if (in) {
        const auto size = in.tellg();
        if (size >= 0) {
            std::string data(static_cast<size_t>(size), '\0');
            if (in.seekg(0).read(data.data(), size)) return data;
        }
    }
    throw std::wstring(chinese ? L"无法读取文件。\n" : L"Could not read the file.\n") + path.wstring();
}

void write(const fs::path& path, const File& data, bool chinese) {
    if (data) {
        auto temp = path;
        temp += L".tmp." + std::to_wstring(GetCurrentProcessId());
        const auto file = CreateFileW(temp.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW,
            FILE_ATTRIBUTE_NORMAL, nullptr);
        if (file != INVALID_HANDLE_VALUE) {
            DWORD written = 0;
            const bool ok = data->size() <= MAXDWORD &&
                WriteFile(file, data->data(), static_cast<DWORD>(data->size()), &written, nullptr) &&
                written == data->size() && FlushFileBuffers(file);
            CloseHandle(file);
            if (ok && MoveFileExW(temp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING)) return;
            DeleteFileW(temp.c_str());
        }
    } else if (DeleteFileW(path.c_str()) || GetLastError() == ERROR_FILE_NOT_FOUND) {
        return;
    }
    throw std::wstring(chinese ? L"无法写入文件。\n" : L"Could not write the file.\n") + path.wstring();
}

struct Change {
    fs::path path;
    File before;
    File after;
};

void writeChanges(const std::vector<Change>& changes, bool chinese) {
    size_t done = 0;
    try {
        for (const auto& change : changes) {
            check(read(change.path, chinese) == change.before, chinese);
            if (change.before != change.after) write(change.path, change.after, chinese);
            ++done;
        }
    } catch (const std::wstring& error) {
        bool rolledBack = true;
        while (done > 0) {
            const auto& change = changes[--done];
            if (change.before == change.after) continue;
            try { write(change.path, change.before, chinese); }
            catch (const std::wstring&) { rolledBack = false; }
        }
        if (rolledBack) throw;
        throw error + (chinese ? L"\n自动还原未完成，请检查机模文件。" :
            L"\nAutomatic rollback was incomplete. Check the aircraft files.");
    }
}

struct OperationLock {
    HANDLE handle;
    ~OperationLock() { if (handle != INVALID_HANDLE_VALUE) CloseHandle(handle); }
};
} // namespace

void applyHud(const fs::path& folder, Action action, bool chinese) {
    const bool remove = action == Action::Remove;
    const auto root = fs::absolute(folder);
    const OperationLock lock{CreateFileW((root / L".hud_install.lock").c_str(), GENERIC_WRITE, 0,
        nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_TEMPORARY | FILE_FLAG_DELETE_ON_CLOSE, nullptr)};
    if (lock.handle == INVALID_HANDLE_VALUE) {
        throw std::wstring(chinese ? L"无法打开机模目录进行写入。\n" :
            L"Could not open the aircraft folder for writing.\n") + root.wstring();
    }
    const auto lr = root / L"A330.acf";
    const auto a332 = root / acfPath;
    const bool hasLr = fs::is_regular_file(lr);
    const bool hasA332 = fs::is_regular_file(a332);
    std::vector<fs::path> acfs;
    for (const auto& name : {L"a320.acf", L"a320_StdDef.acf"}) {
        const auto path = root / name;
        if (fs::is_regular_file(path)) acfs.push_back(path);
    }
    const bool a320 = !acfs.empty();
    check((hasLr + hasA332 + a320) == 1, chinese);
    if (!a320) acfs.push_back(hasLr ? lr : a332);
    const auto& assets = a320 ? a320Assets : a330Assets;
    const auto backup = [](fs::path path) { return path.concat(L".hud_backup"); };
    const auto checkCockpit = [&](const fs::path& relativePath) {
        const auto cockpit = root / relativePath;
        if (!a320) {
            const auto relative = fs::relative(cockpit, root / L"objects");
            check(!relative.empty() && *relative.begin() != L"..", chinese);
        } else {
            const auto relative = fs::relative(cockpit, root);
            check(!relative.empty() && *relative.begin() != L"..", chinese);
        }
        return cockpit;
    };
    if (action == Action::Restore) {
        std::vector<std::pair<fs::path, std::string>> originals;
        fs::path cockpitRel;
        for (const auto& acf : acfs) {
            auto original = read(backup(acf), chinese);
            if (!original) throw std::wstring(chinese ? L"未找到 HUD 备份。" : L"No HUD backup found.");
            const auto saved = patchAcf(*original, a320, true, chinese);
            check(!saved.installed, chinese);
            if (cockpitRel.empty()) cockpitRel = saved.cockpit;
            else check(cockpitRel == saved.cockpit, chinese);
            originals.emplace_back(acf, std::move(*original));
        }
        const auto cockpit = checkCockpit(cockpitRel);
        auto mesh = read(backup(cockpit), chinese, true);
        patchCockpit(*mesh, a320, false, true, chinese);
        std::vector<Change> changes;
        for (size_t i = 0; i < assets.size(); ++i) {
            auto path = root / assets[i];
            auto current = read(path, chinese);
            checkAsset(i, path, current, a320, chinese);
            changes.push_back({path, std::move(current), std::nullopt});
        }
        changes.push_back({cockpit, read(cockpit, chinese), std::move(mesh)});
        for (auto& [acf, original] : originals) {
            changes.push_back({acf, read(acf, chinese), std::move(original)});
        }
        writeChanges(changes, chinese);
        return;
    }
    std::vector<Change> acfChanges;
    std::vector<Change> acfBackups;
    fs::path cockpitRel;
    bool installed = false;
    for (size_t idx = 0; idx < acfs.size(); ++idx) {
        const auto& acf = acfs[idx];
        auto aircraft = read(acf, chinese, true);
        check(aircraft->find(a320 ? "CalibraHUD.obj" : "ToLissHUD.obj") == std::string::npos, chinese);
        auto updated = *aircraft;
        const auto state = patchAcf(updated, a320, remove, chinese);
        if (idx == 0) {
            cockpitRel = state.cockpit;
            installed = state.installed;
        } else {
            check(cockpitRel == state.cockpit && installed == state.installed, chinese);
        }
        if (!remove && !installed) acfBackups.push_back({backup(acf), std::nullopt, aircraft});
        acfChanges.push_back({acf, std::move(aircraft), std::move(updated)});
    }
    const auto cockpit = checkCockpit(cockpitRel);
    auto model = read(cockpit, chinese, true);
    auto patched = *model;
    const bool legacy = !a320 && installed && model->find("# CalibraHUD counts ") == model->npos;
    patchCockpit(patched, a320, installed, remove, chinese);
    if (remove && !installed) return;

    std::vector<Change> changes;
    for (size_t i = 0; i < assets.size(); ++i) {
        const auto path = root / assets[i];
        auto current = read(path, chinese);
        // An aircraft update can replace both patched aircraft files and leave our assets behind.
        checkAsset(i, path, current, a320, chinese);
        File next;
        if (!remove) next = assetData(i, a320);
        else if (legacy) next = read(fs::path(path).concat(L".hud_backup"), chinese);
        changes.push_back({path, std::move(current), std::move(next)});
    }
    if (!remove && !installed) {
        // Keep the first clean pair across reinstalls and removals.
        bool hasAny = false, hasAll = true;
        for (const auto& entry : acfBackups) {
            auto saved = read(entry.path, chinese);
            hasAny = hasAny || saved.has_value();
            hasAll = hasAll && saved.has_value();
        }
        auto savedMesh = read(backup(cockpit), chinese);
        hasAny = hasAny || savedMesh.has_value();
        hasAll = hasAll && savedMesh.has_value();
        check(hasAny == hasAll, chinese);
        if (!hasAny) {
            changes.insert(changes.begin(), acfBackups.begin(), acfBackups.end());
            changes.insert(changes.begin() + acfBackups.size(), {backup(cockpit), std::nullopt, model});
        }
    }
    changes.push_back({cockpit, std::move(model), std::move(patched)});
    changes.insert(changes.end(), acfChanges.begin(), acfChanges.end());
    writeChanges(changes, chinese);
}
