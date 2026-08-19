#include "RgbPreview.h"
#include "JointDefinitions.h"

#include <algorithm>
#include <array>
#include <commctrl.h>
#include <shlobj.h>
#include <shobjidl.h>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {
constexpr wchar_t ClassName[] = L"FemtoBoltRgbJointPreview";
constexpr int HotkeyStartId = 1;
constexpr int HotkeyStopId = 2;
constexpr int PathEditId = 100;
constexpr int BrowseButtonId = 101;
constexpr int StartButtonId = 102;
constexpr int StopButtonId = 103;
constexpr int StartHotkeyId = 104;
constexpr int StopHotkeyId = 105;
constexpr int ApplyHotkeysId = 106;
constexpr int StatusLabelId = 107;
constexpr int ToolbarHeight = 82;
constexpr int StatusHeight = 26;
constexpr std::array<COLORREF, 8> Colors = {
    RGB(0,255,255), RGB(255,165,0), RGB(0,255,0), RGB(255,0,255),
    RGB(255,80,80), RGB(80,160,255), RGB(255,255,0), RGB(160,80,255)};

std::filesystem::path KnownFolder(REFKNOWNFOLDERID id) {
    PWSTR value = nullptr;
    if (FAILED(SHGetKnownFolderPath(id, KF_FLAG_DEFAULT, nullptr, &value))) return {};
    std::filesystem::path result(value);
    CoTaskMemFree(value);
    return result;
}

std::wstring ReadIniString(const std::filesystem::path& file,
    const wchar_t* key, const std::wstring& fallback) {
    std::array<wchar_t, 32768> value{};
    GetPrivateProfileStringW(L"Recording", key, fallback.c_str(),
        value.data(), static_cast<DWORD>(value.size()), file.c_str());
    return value.data();
}
}

RgbPreview::~RgbPreview() { if (window_) DestroyWindow(window_); }

void RgbPreview::Create() {
    LoadSettings();
    INITCOMMONCONTROLSEX controls{sizeof(controls), ICC_WIN95_CLASSES};
    InitCommonControlsEx(&controls);
    WNDCLASSW wc{};
    wc.lpfnWndProc = WndProc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.lpszClassName = ClassName;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_BTNFACE + 1);
    RegisterClassW(&wc);
    window_ = CreateWindowExW(0, ClassName, L"Femto Bolt 数据与骨骼视频录制",
        WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT, 1400, 900,
        nullptr, nullptr, wc.hInstance, this);
    if (!window_) throw std::runtime_error("Cannot create preview window");
    CreateControls();
    ShowWindow(window_, SW_SHOW);
    UpdateWindow(window_);
    if (!RegisterConfiguredHotkeys(startBinding_, stopBinding_)) {
        SetStatus(L"空闲；全局快捷键注册失败，请修改快捷键后点击“应用快捷键”");
        MessageBoxW(window_, L"默认或已保存的全局快捷键已被其他程序占用。\n"
            L"按钮仍可正常使用，请修改快捷键后点击“应用快捷键”。",
            L"快捷键冲突", MB_OK | MB_ICONWARNING);
    } else SetStatus(L"空闲");
}

void RgbPreview::CreateControls() {
    const HINSTANCE instance = GetModuleHandleW(nullptr);
    auto makeStatic = [&](const wchar_t* text) {
        return CreateWindowExW(0, L"STATIC", text, WS_CHILD | WS_VISIBLE | SS_LEFT,
            0, 0, 0, 0, window_, nullptr, instance, nullptr);
    };
    pathLabel_ = makeStatic(L"保存目录：");
    pathEdit_ = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", outputDirectory_.c_str(),
        WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL | ES_READONLY,
        0, 0, 0, 0, window_, reinterpret_cast<HMENU>(static_cast<INT_PTR>(PathEditId)), instance, nullptr);
    browseButton_ = CreateWindowExW(0, L"BUTTON", L"浏览…", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
        0, 0, 0, 0, window_, reinterpret_cast<HMENU>(static_cast<INT_PTR>(BrowseButtonId)), instance, nullptr);
    startButton_ = CreateWindowExW(0, L"BUTTON", L"开始录制", WS_CHILD | WS_VISIBLE | BS_DEFPUSHBUTTON,
        0, 0, 0, 0, window_, reinterpret_cast<HMENU>(static_cast<INT_PTR>(StartButtonId)), instance, nullptr);
    stopButton_ = CreateWindowExW(0, L"BUTTON", L"结束录制", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
        0, 0, 0, 0, window_, reinterpret_cast<HMENU>(static_cast<INT_PTR>(StopButtonId)), instance, nullptr);
    startHotkeyLabel_ = makeStatic(L"开始快捷键：");
    startHotkey_ = CreateWindowExW(WS_EX_CLIENTEDGE, HOTKEY_CLASSW, nullptr,
        WS_CHILD | WS_VISIBLE | WS_TABSTOP, 0, 0, 0, 0, window_,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(StartHotkeyId)), instance, nullptr);
    stopHotkeyLabel_ = makeStatic(L"结束快捷键：");
    stopHotkey_ = CreateWindowExW(WS_EX_CLIENTEDGE, HOTKEY_CLASSW, nullptr,
        WS_CHILD | WS_VISIBLE | WS_TABSTOP, 0, 0, 0, 0, window_,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(StopHotkeyId)), instance, nullptr);
    applyHotkeysButton_ = CreateWindowExW(0, L"BUTTON", L"应用快捷键",
        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 0, 0, 0, 0, window_,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(ApplyHotkeysId)), instance, nullptr);
    statusLabel_ = CreateWindowExW(0, L"STATIC", L"空闲", WS_CHILD | WS_VISIBLE | SS_LEFT,
        0, 0, 0, 0, window_, reinterpret_cast<HMENU>(static_cast<INT_PTR>(StatusLabelId)), instance, nullptr);
    SendMessageW(startHotkey_, HKM_SETHOTKEY, ToHotkeyControl(startBinding_), 0);
    SendMessageW(stopHotkey_, HKM_SETHOTKEY, ToHotkeyControl(stopBinding_), 0);
    EnableWindow(stopButton_, FALSE);
    RECT client{};
    GetClientRect(window_, &client);
    LayoutControls(client.right, client.bottom);
}

void RgbPreview::LayoutControls(int width, int height) {
    if (!pathEdit_) return;
    const int margin = 10, rowHeight = 26, buttonWidth = 100, pathLabelWidth = 78;
    const int pathWidth = std::max(160, width - margin * 4 - pathLabelWidth - (buttonWidth * 3 + margin * 2));
    MoveWindow(pathLabel_, margin, 14, pathLabelWidth, rowHeight, TRUE);
    MoveWindow(startHotkeyLabel_, margin, 49, 94, rowHeight, TRUE);
    MoveWindow(stopHotkeyLabel_, 300, 49, 94, rowHeight, TRUE);
    MoveWindow(pathEdit_, margin + pathLabelWidth, 10, pathWidth, rowHeight, TRUE);
    int x = margin * 2 + pathLabelWidth + pathWidth;
    MoveWindow(browseButton_, x, 10, buttonWidth, rowHeight, TRUE);
    x += buttonWidth + margin;
    MoveWindow(startButton_, x, 10, buttonWidth, rowHeight, TRUE);
    x += buttonWidth + margin;
    MoveWindow(stopButton_, x, 10, buttonWidth, rowHeight, TRUE);
    MoveWindow(startHotkey_, 104, 45, 170, rowHeight, TRUE);
    MoveWindow(stopHotkey_, 394, 45, 170, rowHeight, TRUE);
    MoveWindow(applyHotkeysButton_, 580, 45, 112, rowHeight, TRUE);
    MoveWindow(statusLabel_, margin, std::max(ToolbarHeight, height - StatusHeight + 4),
        std::max(0, width - margin * 2), 20, TRUE);
}

bool RgbPreview::ProcessMessages() {
    MSG msg{};
    while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
        if (msg.message == WM_QUIT) return false;
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }
    return window_ && IsWindow(window_);
}

void RgbPreview::Show(RgbBodyFrame frame) {
    frame_ = std::move(frame);
    if (window_) InvalidateRect(window_, nullptr, FALSE);
}

bool RgbPreview::ConsumeCommand(PreviewCommand& command) {
    if (pendingCommand_ == PreviewCommand::None) return false;
    command = pendingCommand_;
    pendingCommand_ = PreviewCommand::None;
    return true;
}

std::filesystem::path RgbPreview::GetOutputDirectory() const { return outputDirectory_; }

void RgbPreview::SetRecording(bool recording) {
    recording_ = recording;
    EnableWindow(pathEdit_, !recording);
    EnableWindow(browseButton_, !recording);
    EnableWindow(startButton_, !recording);
    EnableWindow(stopButton_, recording);
    EnableWindow(startHotkey_, !recording);
    EnableWindow(stopHotkey_, !recording);
    EnableWindow(applyHotkeysButton_, !recording);
    if (!recording && closePending_ && window_) DestroyWindow(window_);
}

void RgbPreview::SetStatus(const std::wstring& status) {
    if (statusLabel_) SetWindowTextW(statusLabel_, status.c_str());
}

void RgbPreview::ShowError(const std::wstring& message) {
    MessageBoxW(window_, message.c_str(), L"Femto Bolt 录制错误", MB_OK | MB_ICONERROR);
}

void RgbPreview::QueueCommand(PreviewCommand command) {
    if (pendingCommand_ == PreviewCommand::None) pendingCommand_ = command;
}

void RgbPreview::BrowseForOutputDirectory() {
    IFileOpenDialog* dialog = nullptr;
    if (FAILED(CoCreateInstance(CLSID_FileOpenDialog, nullptr, CLSCTX_INPROC_SERVER,
        IID_PPV_ARGS(&dialog)))) { ShowError(L"无法打开目录选择器。"); return; }
    DWORD options = 0;
    dialog->GetOptions(&options);
    dialog->SetOptions(options | FOS_PICKFOLDERS | FOS_FORCEFILESYSTEM);
    dialog->SetTitle(L"选择录制文件保存目录");
    IShellItem* initial = nullptr;
    if (SUCCEEDED(SHCreateItemFromParsingName(outputDirectory_.c_str(), nullptr,
        IID_PPV_ARGS(&initial)))) {
        dialog->SetFolder(initial);
        initial->Release();
    }
    if (SUCCEEDED(dialog->Show(window_))) {
        IShellItem* item = nullptr;
        if (SUCCEEDED(dialog->GetResult(&item))) {
            PWSTR path = nullptr;
            if (SUCCEEDED(item->GetDisplayName(SIGDN_FILESYSPATH, &path))) {
                outputDirectory_ = path;
                SetWindowTextW(pathEdit_, outputDirectory_.c_str());
                CoTaskMemFree(path);
                SaveSettings();
            }
            item->Release();
        }
    }
    dialog->Release();
}

bool RgbPreview::RegisterConfiguredHotkeys(const HotkeyBinding& start,
    const HotkeyBinding& stop) {
    UnregisterHotKey(window_, HotkeyStartId);
    UnregisterHotKey(window_, HotkeyStopId);
    hotkeysRegistered_ = false;
    if (!RegisterHotKey(window_, HotkeyStartId, start.modifiers | MOD_NOREPEAT, start.virtualKey)) return false;
    if (!RegisterHotKey(window_, HotkeyStopId, stop.modifiers | MOD_NOREPEAT, stop.virtualKey)) {
        UnregisterHotKey(window_, HotkeyStartId);
        return false;
    }
    hotkeysRegistered_ = true;
    return true;
}

void RgbPreview::ApplyHotkeyControls() {
    const auto start = FromHotkeyControl(static_cast<WORD>(SendMessageW(startHotkey_, HKM_GETHOTKEY, 0, 0)));
    const auto stop = FromHotkeyControl(static_cast<WORD>(SendMessageW(stopHotkey_, HKM_GETHOTKEY, 0, 0)));
    if (!start.virtualKey || !stop.virtualKey || start == stop) {
        ShowError(L"开始与结束快捷键必须有效且不能相同。");
        return;
    }
    const auto previousStart = startBinding_;
    const auto previousStop = stopBinding_;
    if (!RegisterConfiguredHotkeys(start, stop)) {
        RegisterConfiguredHotkeys(previousStart, previousStop);
        SendMessageW(startHotkey_, HKM_SETHOTKEY, ToHotkeyControl(previousStart), 0);
        SendMessageW(stopHotkey_, HKM_SETHOTKEY, ToHotkeyControl(previousStop), 0);
        ShowError(L"快捷键已被其他程序占用，已恢复上一个有效设置。");
        return;
    }
    startBinding_ = start;
    stopBinding_ = stop;
    SaveSettings();
    SetStatus(L"快捷键已保存");
}

WORD RgbPreview::ToHotkeyControl(const HotkeyBinding& binding) {
    BYTE flags = 0;
    if (binding.modifiers & MOD_SHIFT) flags |= HOTKEYF_SHIFT;
    if (binding.modifiers & MOD_CONTROL) flags |= HOTKEYF_CONTROL;
    if (binding.modifiers & MOD_ALT) flags |= HOTKEYF_ALT;
    return MAKEWORD(static_cast<BYTE>(binding.virtualKey), flags);
}

HotkeyBinding RgbPreview::FromHotkeyControl(WORD value) {
    HotkeyBinding result{};
    result.virtualKey = LOBYTE(value);
    const BYTE flags = HIBYTE(value);
    if (flags & HOTKEYF_SHIFT) result.modifiers |= MOD_SHIFT;
    if (flags & HOTKEYF_CONTROL) result.modifiers |= MOD_CONTROL;
    if (flags & HOTKEYF_ALT) result.modifiers |= MOD_ALT;
    return result;
}

void RgbPreview::LoadSettings() {
    const auto local = KnownFolder(FOLDERID_LocalAppData);
    const auto documents = KnownFolder(FOLDERID_Documents);
    settingsPath_ = local / L"FemtoBoltRgbJointDemo" / L"settings.ini";
    outputDirectory_ = ReadIniString(settingsPath_, L"OutputDirectory",
        (documents / L"FemtoBoltRecordings").wstring());
    startBinding_.modifiers = GetPrivateProfileIntW(L"Recording", L"StartModifiers",
        MOD_CONTROL | MOD_ALT, settingsPath_.c_str());
    startBinding_.virtualKey = GetPrivateProfileIntW(L"Recording", L"StartKey", VK_F9, settingsPath_.c_str());
    stopBinding_.modifiers = GetPrivateProfileIntW(L"Recording", L"StopModifiers",
        MOD_CONTROL | MOD_ALT, settingsPath_.c_str());
    stopBinding_.virtualKey = GetPrivateProfileIntW(L"Recording", L"StopKey", VK_F10, settingsPath_.c_str());
    if (!startBinding_.virtualKey || !stopBinding_.virtualKey || startBinding_ == stopBinding_) {
        startBinding_ = {MOD_CONTROL | MOD_ALT, VK_F9};
        stopBinding_ = {MOD_CONTROL | MOD_ALT, VK_F10};
    }
}

void RgbPreview::SaveSettings() const {
    std::error_code ignored;
    std::filesystem::create_directories(settingsPath_.parent_path(), ignored);
    WritePrivateProfileStringW(L"Recording", L"OutputDirectory", outputDirectory_.c_str(), settingsPath_.c_str());
    const auto writeNumber = [this](const wchar_t* key, UINT value) {
        const std::wstring text = std::to_wstring(value);
        WritePrivateProfileStringW(L"Recording", key, text.c_str(), settingsPath_.c_str());
    };
    writeNumber(L"StartModifiers", startBinding_.modifiers);
    writeNumber(L"StartKey", startBinding_.virtualKey);
    writeNumber(L"StopModifiers", stopBinding_.modifiers);
    writeNumber(L"StopKey", stopBinding_.virtualKey);
}

LRESULT CALLBACK RgbPreview::WndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    auto self = reinterpret_cast<RgbPreview*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
    if (msg == WM_NCCREATE) {
        self = static_cast<RgbPreview*>(reinterpret_cast<CREATESTRUCTW*>(lp)->lpCreateParams);
        self->window_ = hwnd;
        SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(self));
    }
    if (!self) return DefWindowProcW(hwnd, msg, wp, lp);
    switch (msg) {
    case WM_COMMAND:
        switch (LOWORD(wp)) {
        case BrowseButtonId: self->BrowseForOutputDirectory(); return 0;
        case StartButtonId: self->QueueCommand(PreviewCommand::StartRecording); return 0;
        case StopButtonId: self->QueueCommand(PreviewCommand::StopRecording); return 0;
        case ApplyHotkeysId: self->ApplyHotkeyControls(); return 0;
        }
        break;
    case WM_HOTKEY:
        if (wp == HotkeyStartId && !self->recording_) self->QueueCommand(PreviewCommand::StartRecording);
        else if (wp == HotkeyStopId && self->recording_) self->QueueCommand(PreviewCommand::StopRecording);
        return 0;
    case WM_KEYDOWN:
        if (wp == VK_ESCAPE) { SendMessageW(hwnd, WM_CLOSE, 0, 0); return 0; }
        break;
    case WM_CLOSE:
        if (self->recording_) {
            self->closePending_ = true;
            self->QueueCommand(PreviewCommand::StopRecording);
            self->SetStatus(L"正在结束录制并封装 MP4…");
            return 0;
        }
        DestroyWindow(hwnd);
        return 0;
    case WM_SIZE: self->LayoutControls(LOWORD(lp), HIWORD(lp)); return 0;
    case WM_PAINT: {
        PAINTSTRUCT ps{};
        HDC dc = BeginPaint(hwnd, &ps);
        RECT client{};
        GetClientRect(hwnd, &client);
        self->Paint(dc, client);
        EndPaint(hwnd, &ps);
        return 0;
    }
    case WM_DESTROY:
        UnregisterHotKey(hwnd, HotkeyStartId);
        UnregisterHotKey(hwnd, HotkeyStopId);
        self->hotkeysRegistered_ = false;
        self->window_ = nullptr;
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

void RgbPreview::Paint(HDC dc, const RECT& client) {
    RECT preview = client;
    preview.top = ToolbarHeight;
    preview.bottom = std::max(preview.top, client.bottom - StatusHeight);
    FillRect(dc, &preview, static_cast<HBRUSH>(GetStockObject(BLACK_BRUSH)));
    if (frame_.bgra.empty() || preview.right <= preview.left || preview.bottom <= preview.top) return;
    const int cw = preview.right - preview.left, ch = preview.bottom - preview.top;
    const float scale = std::min(float(cw) / frame_.width, float(ch) / frame_.height);
    const int dw = int(frame_.width * scale), dh = int(frame_.height * scale);
    const int ox = preview.left + (cw - dw) / 2, oy = preview.top + (ch - dh) / 2;
    BITMAPINFO bi{};
    bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER); bi.bmiHeader.biWidth = frame_.width;
    bi.bmiHeader.biHeight = -frame_.height; bi.bmiHeader.biPlanes = 1;
    bi.bmiHeader.biBitCount = 32; bi.bmiHeader.biCompression = BI_RGB;
    SetStretchBltMode(dc, HALFTONE);
    StretchDIBits(dc, ox, oy, dw, dh, 0, 0, frame_.width, frame_.height,
        frame_.bgra.data(), &bi, DIB_RGB_COLORS, SRCCOPY);
    SetBkMode(dc, TRANSPARENT);
    for (const auto& body : frame_.bodies) {
        const COLORREF color = Colors[body.id % Colors.size()];
        HPEN pen = CreatePen(PS_SOLID, 3, color); HGDIOBJ oldPen = SelectObject(dc, pen);
        HBRUSH brush = CreateSolidBrush(color); HGDIOBJ oldBrush = SelectObject(dc, brush);
        auto point = [&](const JointResult& j) { return POINT{ox + LONG(j.rgbPixel.xy.x * scale), oy + LONG(j.rgbPixel.xy.y * scale)}; };
        for (const auto& bone : Bones) {
            const auto& a = body.joints[bone.first]; const auto& b = body.joints[bone.second];
            if (!a.rgbPixelValid || !b.rgbPixelValid || a.confidence < K4ABT_JOINT_CONFIDENCE_LOW || b.confidence < K4ABT_JOINT_CONFIDENCE_LOW) continue;
            const auto p1 = point(a), p2 = point(b); MoveToEx(dc, p1.x, p1.y, nullptr); LineTo(dc, p2.x, p2.y);
        }
        for (const auto& joint : body.joints) if (joint.rgbPixelValid && joint.confidence >= K4ABT_JOINT_CONFIDENCE_LOW) {
            const auto p = point(joint); Ellipse(dc, p.x - 4, p.y - 4, p.x + 4, p.y + 4);
        }
        const auto& head = body.joints[K4ABT_JOINT_HEAD];
        if (head.rgbPixelValid) {
            const auto p = point(head); const std::wstring label = L"Body ID: " + std::to_wstring(body.id);
            SetTextColor(dc, color); TextOutW(dc, p.x + 8, p.y - 24, label.c_str(), static_cast<int>(label.size()));
        }
        SelectObject(dc, oldBrush); DeleteObject(brush); SelectObject(dc, oldPen); DeleteObject(pen);
    }
}
