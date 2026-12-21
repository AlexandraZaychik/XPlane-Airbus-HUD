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

const std::array assets = {
    L"objects/CalibraHUD.obj", L"objects/CalibraHUDGlass.obj",
    L"objects/CalibraHUD.png", L"objects/CalibraHUD_LIT.png",
};
constexpr std::string_view marker = "# CalibraHUD";
constexpr std::array attachmentNames = {"CalibraHUD.obj", "CalibraHUDGlass.obj"};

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

std::string assetData(size_t i) {
    return std::string(resource((i < 2 ? 107 : 103) + static_cast<unsigned>(i)));
}

constexpr std::string_view v2Arm =
    "ANIM_trans -0.3498581 0.9146750 -3.6828595 -0.3498581 0.9146750 -3.6828595";

// Reconstruct the exact v2 payload without shipping a second copy of the mesh.
bool matchesV2(size_t i, std::string_view data) {
    if (i >= 2) return false;
    auto mesh = assetData(i);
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
    } else if (!replace("# A330 pane v3","# A330 pane v2")) return false;
    return mesh == data;
}

bool knownAsset(size_t i, std::string_view data) {
    const auto old = resource(103 + static_cast<unsigned>(i));
    return data == old || data == assetData(i) ||
           (i < 2 && data == unifiedBindings(std::string(old))) || matchesV2(i,data);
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

struct Aircraft {
    fs::path cockpit;
    bool installed = false;
};

Aircraft patchAcf(std::string& text, bool remove, bool chinese) {
    Aircraft result;
    constexpr std::string_view field = "P _obja/count ";
    constexpr std::string_view prefix = "P _obja/";
    constexpr std::string_view file = "/_v10_att_file_stl ";
    const auto pos = text.find(field);
    check(pos != text.npos && text.find(field, pos + 1) == text.npos, chinese);
    auto value = lineAt(text, pos).substr(field.size());
    int count = 0;
    auto parsed = std::from_chars(value.data(), value.data()+value.size(), count);
    check(parsed.ec == std::errc{} && parsed.ptr == value.data()+value.size() &&
          count > 0 && count < 100000, chinese);
    std::vector<bool> seen(count);
    std::array<int,2> hud{-1,-1};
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
        }
        fs::path path = fs::u8path(name.begin(), name.end());
        if (_wcsicmp(path.filename().c_str(), L"A330_cockpit.obj") == 0) {
            check(result.cockpit.empty() && !path.has_root_path() &&
                  std::find(path.begin(), path.end(), fs::path("..")) == path.end(), chinese);
            result.cockpit = L"objects" / path;
        }
    });
    check(!result.cockpit.empty() && std::count(seen.begin(), seen.end(), true) == count, chinese);
    result.installed = hud[0] >= 0 || hud[1] >= 0;
    if (!result.installed) {
        if (!remove) text.replace(pos, field.size()+value.size(),
            attachmentBlock(count, eol) + std::string(field) + std::to_string(count+2));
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
    const auto desired = attachmentBlock(hud[0], eol);
    if (owned != desired) {
        check(owned == attachmentBlock(hud[0], eol, true), chinese);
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

void patchCockpit(std::string& text, bool installed, bool remove, bool chinese) {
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

    const auto storage = textResource(102);
    const std::string_view mesh(storage);
    const auto vertexEnd = mesh.find("\n\n");
    const auto indexStart = vertexEnd + 2;
    const auto commandStart = mesh.find("\n\n", indexStart) + 2;
    const auto vertexRows = mesh.substr(0, vertexEnd + 1);
    std::string newVertices;
    addLines(newVertices, vertexRows, eol);
    const auto addedVertices = std::count(vertexRows.begin(), vertexRows.end(), '\n');

    std::istringstream numbers{std::string(mesh.substr(indexStart, commandStart - indexStart - 2))};
    std::vector<int> extraIndices;
    for (int index; numbers >> index;) extraIndices.push_back(index);
    if (installed) {
        check(vertices >= addedVertices && indices >= static_cast<int>(extraIndices.size()), chinese);
        vertices -= static_cast<int>(addedVertices);
        indices -= static_cast<int>(extraIndices.size());
    }
    for (auto& index : extraIndices) index += vertices;
    std::string newIndices;
    if (text[indexEnd - 1] != '\n') newIndices.append(eol);
    for (size_t i = 0; i < extraIndices.size();) {
        const size_t count = extraIndices.size() - i >= 10 ? 10 : 1;
        newIndices += count == 10 ? "IDX10" : "IDX";
        for (size_t j = 0; j < count; ++j) newIndices += " " + std::to_string(extraIndices[i++]);
        newIndices.append(eol);
    }

    std::string commands(eol);
    std::istringstream commandRows{std::string(mesh.substr(commandStart))};
    for (std::string row; std::getline(commandRows, row);) {
        if (row.starts_with("TRIS ")) {
            const auto end = row.find(' ', 5);
            row.replace(5, end - 5, std::to_string(indices + std::stoi(row.substr(5, end - 5))));
        }
        commands.append(row).append(eol);
    }
    const auto previousCommands = unifiedBindings(commands);
    auto updatedCommands = previousCommands;
    const auto arm = updatedCommands.find("ANIM_trans -0.3498581 ");
    check(arm != std::string::npos, chinese);
    updatedCommands.replace(arm, updatedCommands.find_first_of("\r\n",arm)-arm,resource(110));
    const auto original = std::string(lineAt(text, countsAt));
    const auto header = "# CalibraHUD counts ";
    if (installed) {
        auto v2Commands = previousCommands;
        v2Commands.replace(arm,v2Commands.find_first_of("\r\n",arm)-arm,v2Arm);
        if (text.find(updatedCommands) != text.npos) commands = updatedCommands;
        else if (text.find(v2Commands) != text.npos) commands = v2Commands;
        else if (text.find(previousCommands) != text.npos) commands = previousCommands;
        auto cmd = text.find(commands);
        check(firstIndex >= newVertices.size() && indexEnd >= newIndices.size() &&
              text.compare(firstIndex-newVertices.size(), newVertices.size(), newVertices) == 0 &&
              text.compare(indexEnd-newIndices.size(), newIndices.size(), newIndices) == 0 &&
              cmd != text.npos && cmd >= indexEnd && text.find(commands, cmd+1) == text.npos, chinese);
        auto saved = text.find(header);
        std::string restored = "POINT_COUNTS " + std::to_string(vertices) + " " +
            std::to_string(lines) + " " + std::to_string(lights) + " " + std::to_string(indices);
        size_t length = original.size();
        if (saved != text.npos) {
            check(saved == countsAt + length + eol.size(), chinese);
            auto row = lineAt(text, saved);
            restored = row.substr(std::string_view(header).size());
            int v, l, t, n;
            std::istringstream input(restored);
            check((input >> keyword >> v >> l >> t >> n) && keyword == "POINT_COUNTS" &&
                  v == vertices && l == lines && t == lights && n == indices, chinese);
            length += eol.size() + row.size();
        }
        if (!remove) {
            text.replace(cmd, commands.size(), updatedCommands);
            return;
        }
        text.erase(cmd, commands.size());
        text.erase(indexEnd-newIndices.size(), newIndices.size());
        text.erase(firstIndex-newVertices.size(), newVertices.size());
        text.replace(countsAt, length, restored);
        check(text.find(marker) == text.npos && text.find("CalibraHUD/") == text.npos &&
              text.find("ToLissHUD/") == text.npos, chinese);
        return;
    }
    text.append(updatedCommands);
    text.insert(indexEnd, newIndices);
    text.insert(firstIndex, newVertices);
    text.replace(countsAt, original.size(),
        "POINT_COUNTS " + std::to_string(vertices + addedVertices) + " " + std::to_string(lines) +
        " " + std::to_string(lights) + " " + std::to_string(indices + extraIndices.size()) +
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
    check(fs::is_regular_file(lr) != fs::is_regular_file(root / acfPath), chinese);
    const auto acf = fs::is_regular_file(lr) ? lr : root / acfPath;
    const auto backup = [](fs::path path) { return path.concat(L".hud_backup"); };
    if (action == Action::Restore) {
        auto original = read(backup(acf), chinese);
        if (!original) throw std::wstring(chinese ? L"未找到 HUD 备份。" : L"No HUD backup found.");
        const auto saved = patchAcf(*original, true, chinese);
        check(!saved.installed, chinese);
        const auto cockpit = root / saved.cockpit;
        const auto relative = fs::relative(cockpit, root / L"objects");
        check(!relative.empty() && *relative.begin() != L"..", chinese);
        auto mesh = read(backup(cockpit), chinese, true);
        patchCockpit(*mesh, false, true, chinese);
        std::vector<Change> changes;
        for (size_t i = 0; i < assets.size(); ++i) {
            auto path = root / assets[i];
            auto current = read(path, chinese);
            check(!current || knownAsset(i,*current), chinese);
            changes.push_back({path, std::move(current), std::nullopt});
        }
        changes.push_back({cockpit, read(cockpit, chinese), std::move(mesh)});
        changes.push_back({acf, read(acf, chinese), std::move(original)});
        writeChanges(changes, chinese);
        return;
    }
    auto aircraft = read(acf, chinese, true);
    check(aircraft->find("ToLissHUD.obj") == std::string::npos, chinese);
    auto updated = *aircraft;
    const auto state = patchAcf(updated, remove, chinese);
    const auto cockpit = root / state.cockpit;
    const auto relative = fs::relative(cockpit, root / L"objects");
    check(!relative.empty() && *relative.begin() != L"..", chinese);
    auto model = read(cockpit, chinese, true);
    auto patched = *model;
    const bool legacy = state.installed && model->find("# CalibraHUD counts ") == model->npos;
    patchCockpit(patched, state.installed, remove, chinese);
    if (remove && !state.installed) return;

    std::vector<Change> changes;
    for (size_t i = 0; i < assets.size(); ++i) {
        const auto path = root / assets[i];
        auto current = read(path, chinese);
        auto expected = assetData(i);
        check(!current || (state.installed && knownAsset(i,*current)), chinese);
        File next;
        if (!remove) next = std::move(expected);
        else if (legacy) next = read(fs::path(path).concat(L".hud_backup"), chinese);
        changes.push_back({path, std::move(current), std::move(next)});
    }
    if (!remove && !state.installed) {
        // Keep the first clean pair across reinstalls and removals.
        auto savedAcf = read(backup(acf), chinese);
        auto savedMesh = read(backup(cockpit), chinese);
        check(savedAcf.has_value() == savedMesh.has_value(), chinese);
        if (!savedAcf) {
            changes.insert(changes.begin(), {
                {backup(acf), std::nullopt, aircraft},
                {backup(cockpit), std::nullopt, model}
            });
        }
    }
    changes.push_back({cockpit, std::move(model), std::move(patched)});
    changes.push_back({acf, std::move(aircraft), std::move(updated)});
    writeChanges(changes, chinese);
}
