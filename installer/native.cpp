#include <windows.h>
#include <shellapi.h>
#include <shobjidl.h>
#include <string>
#include <thread>

#include "model.hpp"

#pragma comment(linker, "/manifestdependency:\"type='win32' name='Microsoft.Windows.Common-Controls' version='6.0.0.0' processorArchitecture='*' publicKeyToken='6595b64144ccf1df' language='*'\"")

namespace {
constexpr wchar_t title[] = L"ToLiss A320 / LR A333 / Calibra A332  ·  HUD v0.3";
constexpr UINT finished = WM_APP + 1;
enum ControlId { editId = 100, browseId, installId, removeId, restoreId, languageId };

HWND supported, window, pathBox, label, browseButton, installButton, removeButton, restoreButton, languageButton, statusLine;
bool chinese, succeeded;
std::thread operation;
std::wstring result;

const wchar_t* tr(const wchar_t* zh, const wchar_t* en) {
    return chinese ? zh : en;
}

std::wstring selectedPath() {
    wchar_t buffer[32768]{};
    GetWindowTextW(pathBox, buffer, ARRAYSIZE(buffer));
    const std::wstring value(buffer);
    const auto start = value.find_first_not_of(L" \"\t");
    if (start == std::wstring::npos) return {};
    return value.substr(start, value.find_last_not_of(L" \"\t") - start + 1);
}

void refresh() {
    SetWindowTextW(supported, tr(L"适用机模", L"Supported aircraft"));
    SetWindowTextW(label, tr(L"机模目录（包含 .acf 文件）", L"Aircraft folder (containing the .acf file)"));
    SetWindowTextW(browseButton, tr(L"浏览…", L"Browse…"));
    SetWindowTextW(installButton, tr(L"添加 HUD 模型", L"Add HUD model"));
    SetWindowTextW(restoreButton, tr(L"还原备份", L"Restore backup"));
    SetWindowTextW(removeButton, tr(L"删除 HUD 模型", L"Remove HUD model"));
    SetWindowTextW(languageButton, tr(L"English", L"简体中文"));
    SetWindowTextW(statusLine, tr(L"请先关闭 X-Plane。插件需单独复制，移除模型时保留插件。",
        L"Close X-Plane first. Copy the plugin separately. Removing the model keeps the plugin."));
}

void browse() {
    IFileOpenDialog* dialog = nullptr;
    if (FAILED(CoCreateInstance(CLSID_FileOpenDialog, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&dialog)))) {
        MessageBoxW(window, tr(L"无法打开文件夹选择器，可以直接粘贴目录。",
            L"Could not open the folder picker. You can paste the path directly."), title, MB_ICONERROR);
        return;
    }
    DWORD options = 0;
    dialog->GetOptions(&options);
    dialog->SetOptions(options | FOS_PICKFOLDERS | FOS_FORCEFILESYSTEM | FOS_PATHMUSTEXIST);
    dialog->SetTitle(tr(L"选择 ToLiss A320 / LR A333 / Calibra A332 机模目录",
        L"Select the ToLiss A320 / LR A333 / Calibra A332 aircraft folder"));
    dialog->SetOkButtonLabel(tr(L"选择文件夹", L"Select Folder"));

    IShellItem* start = nullptr;
    const auto path = selectedPath();
    if (!path.empty() && SUCCEEDED(SHCreateItemFromParsingName(path.c_str(), nullptr, IID_PPV_ARGS(&start)))) {
        dialog->SetFolder(start);
        start->Release();
    }
    IShellItem* picked = nullptr;
    if (SUCCEEDED(dialog->Show(window)) && SUCCEEDED(dialog->GetResult(&picked))) {
        PWSTR folder = nullptr;
        if (SUCCEEDED(picked->GetDisplayName(SIGDN_FILESYSPATH, &folder))) {
            SetWindowTextW(pathBox, folder);
            CoTaskMemFree(folder);
        }
        picked->Release();
    }
    dialog->Release();
}

void enableControls(bool enable) {
    for (auto handle : {pathBox, browseButton, removeButton, restoreButton, installButton, languageButton}) {
        EnableWindow(handle, enable);
    }
}

void startOperation(Action action) {
    auto path = selectedPath();
    if (path.empty()) {
        browse();
        return;
    }
    if (action == Action::Restore && MessageBoxW(window,
        tr(L"还原将覆盖机模和座舱文件，备份后的修改会丢失。继续吗？",
           L"Overwrite aircraft and cockpit files? Changes since the backup will be lost."),
        title, MB_YESNO | MB_ICONWARNING | MB_DEFBUTTON2) != IDYES) return;
    enableControls(false);
    SetWindowTextW(statusLine, action == Action::Restore ? tr(L"正在还原备份…", L"Restoring backup…") :
        action == Action::Remove ? tr(L"正在删除 HUD 模型…", L"Removing HUD model…") :
        tr(L"正在添加 HUD 模型…", L"Adding HUD model…"));
    operation = std::thread([path = std::move(path), action] {
        succeeded = false;
        try {
            applyHud(path, action, chinese);
            result = action == Action::Restore ? tr(L"已还原备份。", L"Backup restored.") :
                action == Action::Remove ? tr(L"已移除 HUD 模型。", L"HUD model removed.") :
                tr(L"HUD 模型已安装。", L"HUD model installed.");
            succeeded = true;
        } catch (const std::wstring& error) {
            result = error;
        } catch (...) {
            result = tr(L"处理机模文件时出错。", L"Could not process the aircraft files.");
        }
        PostMessageW(window, finished, 0, 0);
    });
}

LRESULT CALLBACK windowProc(HWND hwnd, UINT message, WPARAM wp, LPARAM lp) {
    switch (message) {
    case DM_GETDEFID:
        return MAKELONG(installId, DC_HASDEFID);
    case WM_CTLCOLORSTATIC:
        SetBkColor(reinterpret_cast<HDC>(wp), GetSysColor(COLOR_WINDOW));
        return reinterpret_cast<LRESULT>(GetSysColorBrush(COLOR_WINDOW));
    case WM_COMMAND:
        if (!operation.joinable()) {
            switch (LOWORD(wp)) {
            case browseId: browse(); break;
            case installId: startOperation(Action::Add); break;
            case removeId: startOperation(Action::Remove); break;
            case restoreId: startOperation(Action::Restore); break;
            case languageId: chinese = !chinese; refresh(); break;
            }
        }
        return 0;
    case WM_DROPFILES: {
        auto drop = reinterpret_cast<HDROP>(wp);
        wchar_t path[32768];
        if (!operation.joinable() && DragQueryFileW(drop, 0, path, ARRAYSIZE(path))) {
            SetWindowTextW(pathBox, path);
        }
        DragFinish(drop);
        return 0;
    }
    case finished:
        operation.join();
        enableControls(true);
        refresh();
        MessageBoxW(hwnd, result.c_str(), title, succeeded ? MB_ICONINFORMATION : MB_ICONERROR);
        return 0;
    case WM_CLOSE:
        if (operation.joinable()) return 0;
        break;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(hwnd, message, wp, lp);
}
} // namespace

int WINAPI wWinMain(HINSTANCE app, HINSTANCE, PWSTR, int show) {
    SetProcessDPIAware();
    const auto com = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    chinese = PRIMARYLANGID(GetUserDefaultUILanguage()) == LANG_CHINESE;

    WNDCLASSW type{};
    type.hInstance = app;
    type.lpfnWndProc = windowProc;
    type.lpszClassName = L"CalibraHUDInstaller";
    type.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    type.hbrBackground = GetSysColorBrush(COLOR_WINDOW);
    RegisterClassW(&type);
    const auto scale = [](int value) { return MulDiv(value, GetDpiForSystem(), 96); };
    const DWORD style = WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX;
    RECT bounds{0, 0, scale(580), scale(334)};
    AdjustWindowRect(&bounds, style, FALSE);
    const int width = bounds.right - bounds.left, height = bounds.bottom - bounds.top;
    RECT screen{};
    SystemParametersInfoW(SPI_GETWORKAREA, 0, &screen, 0);
    window = CreateWindowW(type.lpszClassName, title, style,
        screen.left + (screen.right - screen.left - width) / 2,
        screen.top + (screen.bottom - screen.top - height) / 2, width, height,
        nullptr, nullptr, app, nullptr);
    if (!window) {
        if (SUCCEEDED(com)) CoUninitialize();
        return 1;
    }

    HFONT font = CreateFontW(-scale(16), 0, 0, 0, FW_NORMAL, 0, 0, 0, DEFAULT_CHARSET,
        0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
    const auto control = [&](LPCWSTR type, int id, int x, int y, int w, int h, DWORD flags = 0) {
        auto child = CreateWindowExW(id == editId ? WS_EX_CLIENTEDGE : 0, type, L"",
            WS_CHILD | WS_VISIBLE | (id ? WS_TABSTOP : 0) | flags,
            scale(x), scale(y), scale(w), scale(h), window, reinterpret_cast<HMENU>(static_cast<INT_PTR>(id)),
            app, nullptr);
        SendMessageW(child, WM_SETFONT, reinterpret_cast<WPARAM>(font), TRUE);
        return child;
    };
    supported = control(L"STATIC", 0, 22, 20, 400, 24);
    SetWindowTextW(control(L"STATIC", 0, 22, 50, 96, 72), L"ToLiss\r\nLR\r\nCalibra");
    SetWindowTextW(control(L"STATIC", 0, 120, 50, 280, 72), L"A320\r\nA333\r\nA332");
    label = control(L"STATIC", 0, 22, 132, 536, 24);
    pathBox = control(L"EDIT", editId, 22, 164, 420, 32, ES_AUTOHSCROLL);
    browseButton = control(L"BUTTON", browseId, 452, 163, 106, 34);
    statusLine = control(L"STATIC", 0, 22, 212, 536, 58);
    installButton = control(L"BUTTON", installId, 22, 275, 170, 37, BS_DEFPUSHBUTTON);
    removeButton = control(L"BUTTON", removeId, 205, 275, 170, 37);
    restoreButton = control(L"BUTTON", restoreId, 388, 275, 170, 37);
    languageButton = control(L"BUTTON", languageId, 452, 16, 106, 32);
    refresh();

    int argc = 0;
    auto argv = CommandLineToArgvW(GetCommandLineW(), &argc);
    if (argc > 1) SetWindowTextW(pathBox, argv[1]);
    LocalFree(argv);
    DragAcceptFiles(window, TRUE);
    ShowWindow(window, show);
    SetFocus(pathBox);

    MSG message{};
    while (GetMessageW(&message, nullptr, 0, 0) > 0) {
        if (!IsDialogMessageW(window, &message)) {
            TranslateMessage(&message);
            DispatchMessageW(&message);
        }
    }
    DeleteObject(font);
    if (SUCCEEDED(com)) CoUninitialize();
    return 0;
}
