#include "RgbPreview.h"
#include "JointDefinitions.h"

#include <algorithm>
#include <array>
#include <commctrl.h>
#include <iterator>
#include <shlobj.h>
#include <shobjidl.h>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {
constexpr wchar_t ClassName[] = L"FemtoBoltRgbJointPreview";
constexpr int HotkeyStartId = 1;
constexpr int HotkeyStopId = 2;
constexpr UINT HotkeyTriggeredMessage = WM_APP + 1;
constexpr int PathEditId = 100;
constexpr int BrowseButtonId = 101;
constexpr int StartButtonId = 102;
constexpr int StopButtonId = 103;
constexpr int StartHotkeyId = 104;
constexpr int StopHotkeyId = 105;
constexpr int ApplyHotkeysId = 106;
constexpr int StatusLabelId = 107;
constexpr int NameEditId = 108;
constexpr int SidebarWidth = 340;
constexpr COLORREF ToolbarColor = RGB(245, 247, 250);
constexpr COLORREF StatusColor = RGB(232, 236, 241);
constexpr COLORREF PrimaryTextColor = RGB(31, 41, 55);
constexpr COLORREF SecondaryTextColor = RGB(91, 101, 116);
constexpr std::array<COLORREF, 8> Colors = {
    RGB(0,255,255), RGB(255,165,0), RGB(0,255,0), RGB(255,0,255),
    RGB(255,80,80), RGB(80,160,255), RGB(255,255,0), RGB(160,80,255)};
// Keep keyboard state outside RgbPreview so the class layout stays compatible
// with the previous release during an incremental build.
std::array<bool, 256> RawKeysDown{};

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

RgbPreview::~RgbPreview() {
    if (window_) DestroyWindow(window_);
    UnregisterRawKeyboardInput();
    DestroyBackBuffer();
    if (uiFont_) DeleteObject(uiFont_);
    if (titleFont_) DeleteObject(titleFont_);
    if (smallFont_) DeleteObject(smallFont_);
    if (toolbarBrush_) DeleteObject(toolbarBrush_);
    if (statusBrush_) DeleteObject(statusBrush_);
}

void RgbPreview::Create() {
    LoadSettings();
    toolbarBrush_ = CreateSolidBrush(ToolbarColor);
    statusBrush_ = CreateSolidBrush(StatusColor);
    const int dpi = static_cast<int>(GetDpiForSystem());
    uiFont_ = CreateFontW(-MulDiv(10, dpi, 72), 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE,
        DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
        DEFAULT_PITCH | FF_DONTCARE, L"Segoe UI");
    titleFont_ = CreateFontW(-MulDiv(18, dpi, 72), 0, 0, 0, FW_SEMIBOLD, FALSE, FALSE, FALSE,
        DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
        DEFAULT_PITCH | FF_DONTCARE, L"Segoe UI");
    smallFont_ = CreateFontW(-MulDiv(9, dpi, 72), 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE,
        DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
        DEFAULT_PITCH | FF_DONTCARE, L"Segoe UI");
    INITCOMMONCONTROLSEX controls{sizeof(controls), ICC_WIN95_CLASSES};
    InitCommonControlsEx(&controls);
    WNDCLASSW wc{};
    wc.lpfnWndProc = WndProc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.lpszClassName = ClassName;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.hbrBackground = toolbarBrush_;
    RegisterClassW(&wc);
    window_ = CreateWindowExW(0, ClassName, L"Femto Bolt 数据与骨骼视频录制",
        WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN, CW_USEDEFAULT, CW_USEDEFAULT, 1600, 900,
        nullptr, nullptr, wc.hInstance, this);
    if (!window_) throw std::runtime_error("Cannot create preview window");
    CreateControls();
    ShowWindow(window_, SW_SHOW);
    UpdateWindow(window_);
    if (!RegisterConfiguredHotkeys(startBinding_, stopBinding_)) {
        SetStatus(L"空闲；后台快捷键监听器启动失败");
        MessageBoxW(window_, L"后台键盘输入监听器未能启动。\n"
            L"按钮仍可正常使用，也可以将快捷键清空后保存。",
            L"快捷键监听失败", MB_OK | MB_ICONWARNING);
    } else SetStatus(L"空闲");
}

void RgbPreview::CreateControls() {
    const HINSTANCE instance = GetModuleHandleW(nullptr);
    auto makeStatic = [&](const wchar_t* text, DWORD alignment = SS_LEFT) {
        return CreateWindowExW(0, L"STATIC", text,
            WS_CHILD | WS_VISIBLE | alignment | SS_CENTERIMAGE,
            0, 0, 0, 0, window_, nullptr, instance, nullptr);
    };
    titleLabel_ = makeStatic(L"Femto Bolt Recorder");
    subtitleLabel_ = makeStatic(L"关节数据 CSV  ·  H.264 骨骼标注视频");
    recordingBadge_ = makeStatic(L"●  空闲");
    pathLabel_ = makeStatic(L"保存到");
    pathEdit_ = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", outputDirectory_.c_str(),
        WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL | ES_READONLY,
        0, 0, 0, 0, window_, reinterpret_cast<HMENU>(static_cast<INT_PTR>(PathEditId)), instance, nullptr);
    browseButton_ = CreateWindowExW(0, L"BUTTON", L"选择文件夹…", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
        0, 0, 0, 0, window_, reinterpret_cast<HMENU>(static_cast<INT_PTR>(BrowseButtonId)), instance, nullptr);
    nameLabel_ = makeStatic(L"文件名称（自动追加录制开始时间）");
    nameEdit_ = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", customName_.c_str(),
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | ES_AUTOHSCROLL,
        0, 0, 0, 0, window_, reinterpret_cast<HMENU>(static_cast<INT_PTR>(NameEditId)), instance, nullptr);
    startButton_ = CreateWindowExW(0, L"BUTTON", L"●  开始录制", WS_CHILD | WS_VISIBLE | BS_OWNERDRAW,
        0, 0, 0, 0, window_, reinterpret_cast<HMENU>(static_cast<INT_PTR>(StartButtonId)), instance, nullptr);
    stopButton_ = CreateWindowExW(0, L"BUTTON", L"■  结束录制", WS_CHILD | WS_VISIBLE | BS_OWNERDRAW,
        0, 0, 0, 0, window_, reinterpret_cast<HMENU>(static_cast<INT_PTR>(StopButtonId)), instance, nullptr);
    startHotkeyLabel_ = makeStatic(L"开始快捷键");
    startHotkey_ = CreateWindowExW(WS_EX_CLIENTEDGE, HOTKEY_CLASSW, nullptr,
        WS_CHILD | WS_VISIBLE | WS_TABSTOP, 0, 0, 0, 0, window_,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(StartHotkeyId)), instance, nullptr);
    stopHotkeyLabel_ = makeStatic(L"结束快捷键");
    stopHotkey_ = CreateWindowExW(WS_EX_CLIENTEDGE, HOTKEY_CLASSW, nullptr,
        WS_CHILD | WS_VISIBLE | WS_TABSTOP, 0, 0, 0, 0, window_,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(StopHotkeyId)), instance, nullptr);
    applyHotkeysButton_ = CreateWindowExW(0, L"BUTTON", L"保存快捷键",
        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 0, 0, 0, 0, window_,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(ApplyHotkeysId)), instance, nullptr);
    statusLabel_ = CreateWindowExW(0, L"STATIC", L"空闲", WS_CHILD | WS_VISIBLE | SS_LEFT,
        0, 0, 0, 0, window_, reinterpret_cast<HMENU>(static_cast<INT_PTR>(StatusLabelId)), instance, nullptr);

    EnumChildWindows(window_, [](HWND child, LPARAM font) -> BOOL {
        SendMessageW(child, WM_SETFONT, font, TRUE);
        return TRUE;
    }, reinterpret_cast<LPARAM>(uiFont_));
    SendMessageW(titleLabel_, WM_SETFONT, reinterpret_cast<WPARAM>(titleFont_), TRUE);
    SendMessageW(subtitleLabel_, WM_SETFONT, reinterpret_cast<WPARAM>(smallFont_), TRUE);
    SendMessageW(recordingBadge_, WM_SETFONT, reinterpret_cast<WPARAM>(uiFont_), TRUE);
    SendMessageW(statusLabel_, WM_SETFONT, reinterpret_cast<WPARAM>(smallFont_), TRUE);
    SendMessageW(startHotkey_, HKM_SETHOTKEY, ToHotkeyControl(startBinding_), 0);
    SendMessageW(stopHotkey_, HKM_SETHOTKEY, ToHotkeyControl(stopBinding_), 0);
    EnableWindow(stopButton_, FALSE);
    RECT client{};
    GetClientRect(window_, &client);
    LayoutControls(client.right, client.bottom);
}

void RgbPreview::LayoutControls(int width, int height) {
    if (!pathEdit_) return;
    (void)width;
    const int margin = 24;
    const int contentWidth = SidebarWidth - margin * 2;
    MoveWindow(titleLabel_, margin, 16, contentWidth, 34, TRUE);
    MoveWindow(subtitleLabel_, margin, 50, contentWidth, 20, TRUE);
    MoveWindow(recordingBadge_, margin, 78, contentWidth, 26, TRUE);

    MoveWindow(pathLabel_, margin, 122, contentWidth, 22, TRUE);
    MoveWindow(pathEdit_, margin, 148, contentWidth, 32, TRUE);
    MoveWindow(browseButton_, margin, 188, contentWidth, 32, TRUE);
    MoveWindow(nameLabel_, margin, 236, contentWidth, 22, TRUE);
    MoveWindow(nameEdit_, margin, 262, contentWidth, 32, TRUE);

    MoveWindow(startHotkeyLabel_, margin, 318, contentWidth, 22, TRUE);
    MoveWindow(startHotkey_, margin, 344, contentWidth, 32, TRUE);
    MoveWindow(stopHotkeyLabel_, margin, 392, contentWidth, 22, TRUE);
    MoveWindow(stopHotkey_, margin, 418, contentWidth, 32, TRUE);
    MoveWindow(applyHotkeysButton_, margin, 458, contentWidth, 32, TRUE);

    const int statusTop = std::max(506, height - 222);
    MoveWindow(statusLabel_, margin, statusTop, contentWidth, 62, TRUE);
    MoveWindow(startButton_, margin, std::max(576, height - 140), contentWidth, 44, TRUE);
    MoveWindow(stopButton_, margin, std::max(626, height - 88), contentWidth, 44, TRUE);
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
    if (window_) {
        RECT client{};
        GetClientRect(window_, &client);
        const RECT preview = GetPreviewRect(client);
        InvalidateRect(window_, &preview, FALSE);
    }
}

bool RgbPreview::ConsumeCommand(PreviewCommand& command) {
    if (pendingCommand_ == PreviewCommand::None) return false;
    command = pendingCommand_;
    pendingCommand_ = PreviewCommand::None;
    return true;
}

std::filesystem::path RgbPreview::GetOutputDirectory() const { return outputDirectory_; }

std::wstring RgbPreview::GetCustomName() const {
    const int length = GetWindowTextLengthW(nameEdit_);
    std::wstring value(static_cast<size_t>(length) + 1, L'\0');
    GetWindowTextW(nameEdit_, value.data(), length + 1);
    value.resize(static_cast<size_t>(length));
    return value;
}

void RgbPreview::SetRecording(bool recording) {
    recording_ = recording;
    EnableWindow(pathEdit_, !recording);
    EnableWindow(browseButton_, !recording);
    EnableWindow(nameEdit_, !recording);
    EnableWindow(startButton_, !recording);
    EnableWindow(stopButton_, recording);
    EnableWindow(startHotkey_, !recording);
    EnableWindow(stopHotkey_, !recording);
    EnableWindow(applyHotkeysButton_, !recording);
    SetWindowTextW(recordingBadge_, recording ? L"●  录制中" : L"●  空闲");
    InvalidateRect(recordingBadge_, nullptr, TRUE);
    InvalidateRect(startButton_, nullptr, TRUE);
    InvalidateRect(stopButton_, nullptr, TRUE);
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
    SetStatus(L"正在打开文件夹选择器…");
    UpdateWindow(window_);
    IFileOpenDialog* dialog = nullptr;
    if (FAILED(CoCreateInstance(CLSID_FileOpenDialog, nullptr, CLSCTX_INPROC_SERVER,
        IID_PPV_ARGS(&dialog)))) {
        SetStatus(L"目录选择器启动失败");
        ShowError(L"无法打开目录选择器。");
        return;
    }
    DWORD options = 0;
    dialog->GetOptions(&options);
    dialog->SetOptions(options | FOS_PICKFOLDERS | FOS_FORCEFILESYSTEM);
    dialog->SetTitle(L"选择录制文件保存目录");
    const HRESULT showResult = dialog->Show(window_);
    bool pathUpdated = false;
    if (SUCCEEDED(showResult)) {
        IShellItem* item = nullptr;
        if (SUCCEEDED(dialog->GetResult(&item))) {
            PWSTR path = nullptr;
            if (SUCCEEDED(item->GetDisplayName(SIGDN_FILESYSPATH, &path))) {
                outputDirectory_ = path;
                SetWindowTextW(pathEdit_, outputDirectory_.c_str());
                CoTaskMemFree(path);
                SaveSettings();
                pathUpdated = true;
            }
            item->Release();
        }
    }
    dialog->Release();
    if (showResult == HRESULT_FROM_WIN32(ERROR_CANCELLED)) SetStatus(L"空闲");
    else if (FAILED(showResult)) {
        SetStatus(L"目录选择失败");
        ShowError(L"文件夹选择器未能正常打开。");
    } else if (pathUpdated) SetStatus(L"保存目录已更新");
    else SetStatus(L"未能读取所选目录");
}

bool RgbPreview::RegisterConfiguredHotkeys(const HotkeyBinding& start,
    const HotkeyBinding& stop) {
    RawKeysDown.fill(false);
    if (!start.virtualKey && !stop.virtualKey) {
        UnregisterRawKeyboardInput();
        return true;
    }
    if (rawKeyboardRegistered_) return true;
    RAWINPUTDEVICE keyboard{};
    keyboard.usUsagePage = 0x01;
    keyboard.usUsage = 0x06;
    keyboard.dwFlags = RIDEV_INPUTSINK;
    keyboard.hwndTarget = window_;
    rawKeyboardRegistered_ = RegisterRawInputDevices(&keyboard, 1, sizeof(keyboard)) == TRUE;
    return rawKeyboardRegistered_;
}

void RgbPreview::UnregisterRawKeyboardInput() {
    if (!rawKeyboardRegistered_) return;
    RAWINPUTDEVICE keyboard{};
    keyboard.usUsagePage = 0x01;
    keyboard.usUsage = 0x06;
    keyboard.dwFlags = RIDEV_REMOVE;
    keyboard.hwndTarget = nullptr;
    RegisterRawInputDevices(&keyboard, 1, sizeof(keyboard));
    rawKeyboardRegistered_ = false;
    RawKeysDown.fill(false);
}

UINT RgbPreview::CurrentKeyboardModifiers() const {
    UINT modifiers = 0;
    if (RawKeysDown[VK_SHIFT] || RawKeysDown[VK_LSHIFT] || RawKeysDown[VK_RSHIFT]) modifiers |= MOD_SHIFT;
    if (RawKeysDown[VK_CONTROL] || RawKeysDown[VK_LCONTROL] || RawKeysDown[VK_RCONTROL]) modifiers |= MOD_CONTROL;
    if (RawKeysDown[VK_MENU] || RawKeysDown[VK_LMENU] || RawKeysDown[VK_RMENU]) modifiers |= MOD_ALT;
    if (RawKeysDown[VK_LWIN] || RawKeysDown[VK_RWIN]) modifiers |= MOD_WIN;
    return modifiers;
}

void RgbPreview::HandleRawKeyboardInput(HRAWINPUT inputHandle) {
    RAWINPUT input{};
    UINT size = sizeof(input);
    if (GetRawInputData(inputHandle, RID_INPUT, &input, &size, sizeof(RAWINPUTHEADER)) == UINT(-1) ||
        input.header.dwType != RIM_TYPEKEYBOARD) return;
    const UINT virtualKey = input.data.keyboard.VKey;
    if (virtualKey >= RawKeysDown.size() || virtualKey == 0xFF) return;
    const bool pressed = (input.data.keyboard.Flags & RI_KEY_BREAK) == 0;
    const bool firstPress = pressed && !RawKeysDown[virtualKey];
    RawKeysDown[virtualKey] = pressed;
    if (!firstPress) return;
    const UINT modifiers = CurrentKeyboardModifiers();
    if (IsHotkeyMatch(startBinding_, virtualKey, modifiers) && window_)
        PostMessageW(window_, HotkeyTriggeredMessage, HotkeyStartId, 0);
    else if (IsHotkeyMatch(stopBinding_, virtualKey, modifiers) && window_)
        PostMessageW(window_, HotkeyTriggeredMessage, HotkeyStopId, 0);
}

void RgbPreview::ApplyHotkeyControls() {
    const auto start = FromHotkeyControl(static_cast<WORD>(SendMessageW(startHotkey_, HKM_GETHOTKEY, 0, 0)));
    const auto stop = FromHotkeyControl(static_cast<WORD>(SendMessageW(stopHotkey_, HKM_GETHOTKEY, 0, 0)));
    if (!AreHotkeysCompatible(start, stop)) {
        ShowError(L"开始与结束快捷键不能相同；如不需要快捷键，可将任一项清空。");
        return;
    }
    const auto previousStart = startBinding_;
    const auto previousStop = stopBinding_;
    if (!RegisterConfiguredHotkeys(start, stop)) {
        RegisterConfiguredHotkeys(previousStart, previousStop);
        SendMessageW(startHotkey_, HKM_SETHOTKEY, ToHotkeyControl(previousStart), 0);
        SendMessageW(stopHotkey_, HKM_SETHOTKEY, ToHotkeyControl(previousStop), 0);
        ShowError(L"后台键盘输入监听器启动失败，已恢复上一个有效设置。");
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
    customName_ = ReadIniString(settingsPath_, L"CustomName", L"session");
    startBinding_.modifiers = GetPrivateProfileIntW(L"Recording", L"StartModifiers",
        MOD_CONTROL | MOD_ALT, settingsPath_.c_str());
    startBinding_.virtualKey = GetPrivateProfileIntW(L"Recording", L"StartKey", VK_F9, settingsPath_.c_str());
    stopBinding_.modifiers = GetPrivateProfileIntW(L"Recording", L"StopModifiers",
        MOD_CONTROL | MOD_ALT, settingsPath_.c_str());
    stopBinding_.virtualKey = GetPrivateProfileIntW(L"Recording", L"StopKey", VK_F10, settingsPath_.c_str());
    if (!AreHotkeysCompatible(startBinding_, stopBinding_)) {
        startBinding_ = {MOD_CONTROL | MOD_ALT, VK_F9};
        stopBinding_ = {MOD_CONTROL | MOD_ALT, VK_F10};
    }
}

void RgbPreview::SaveSettings() const {
    std::error_code ignored;
    std::filesystem::create_directories(settingsPath_.parent_path(), ignored);
    WritePrivateProfileStringW(L"Recording", L"OutputDirectory", outputDirectory_.c_str(), settingsPath_.c_str());
    WritePrivateProfileStringW(L"Recording", L"CustomName", customName_.c_str(), settingsPath_.c_str());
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
    case WM_ERASEBKGND:
        // The preview is fully composed in an off-screen buffer. Suppressing
        // the class-brush erase prevents the black/white flash between frames.
        return 1;
    case WM_GETMINMAXINFO:
        reinterpret_cast<MINMAXINFO*>(lp)->ptMinTrackSize = POINT{1100, 720};
        return 0;
    case WM_CTLCOLORSTATIC: {
        HDC controlDc = reinterpret_cast<HDC>(wp);
        HWND control = reinterpret_cast<HWND>(lp);
        SetBkMode(controlDc, TRANSPARENT);
        if (control == self->recordingBadge_) {
            SetTextColor(controlDc, self->recording_ ? RGB(210, 46, 54) : SecondaryTextColor);
            return reinterpret_cast<LRESULT>(self->toolbarBrush_);
        }
        if (control == self->statusLabel_) {
            SetTextColor(controlDc, PrimaryTextColor);
            return reinterpret_cast<LRESULT>(self->statusBrush_);
        }
        SetTextColor(controlDc,
            control == self->subtitleLabel_ ? SecondaryTextColor : PrimaryTextColor);
        return reinterpret_cast<LRESULT>(self->toolbarBrush_);
    }
    case WM_DRAWITEM:
        if (self->DrawActionButton(*reinterpret_cast<DRAWITEMSTRUCT*>(lp))) return TRUE;
        break;
    case WM_COMMAND:
        if (LOWORD(wp) == NameEditId && HIWORD(wp) == EN_KILLFOCUS) {
            self->customName_ = self->GetCustomName();
            self->SaveSettings();
            return 0;
        }
        switch (LOWORD(wp)) {
        case BrowseButtonId: self->BrowseForOutputDirectory(); return 0;
        case StartButtonId: self->QueueCommand(PreviewCommand::StartRecording); return 0;
        case StopButtonId: self->QueueCommand(PreviewCommand::StopRecording); return 0;
        case ApplyHotkeysId: self->ApplyHotkeyControls(); return 0;
        }
        break;
    case HotkeyTriggeredMessage:
        if (wp == HotkeyStartId && !self->recording_) self->QueueCommand(PreviewCommand::StartRecording);
        else if (wp == HotkeyStopId && self->recording_) self->QueueCommand(PreviewCommand::StopRecording);
        return 0;
    case WM_INPUT:
        self->HandleRawKeyboardInput(reinterpret_cast<HRAWINPUT>(lp));
        return DefWindowProcW(hwnd, msg, wp, lp);
    case WM_KEYDOWN:
        if (wp == VK_ESCAPE) { SendMessageW(hwnd, WM_CLOSE, 0, 0); return 0; }
        break;
    case WM_CLOSE:
        self->customName_ = self->GetCustomName();
        self->SaveSettings();
        if (self->recording_) {
            self->closePending_ = true;
            self->QueueCommand(PreviewCommand::StopRecording);
            self->SetStatus(L"正在结束录制并封装 MP4…");
            return 0;
        }
        DestroyWindow(hwnd);
        return 0;
    case WM_SIZE:
        self->DestroyBackBuffer();
        self->LayoutControls(LOWORD(lp), HIWORD(lp));
        InvalidateRect(hwnd, nullptr, FALSE);
        return 0;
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
        self->UnregisterRawKeyboardInput();
        self->window_ = nullptr;
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

RECT RgbPreview::GetPreviewRect(const RECT& client) const {
    RECT preview = client;
    preview.left = std::min(client.right, static_cast<LONG>(SidebarWidth));
    return preview;
}

void RgbPreview::DestroyBackBuffer() {
    if (backBufferDc_ && oldBackBufferBitmap_)
        SelectObject(backBufferDc_, oldBackBufferBitmap_);
    if (backBufferBitmap_) DeleteObject(backBufferBitmap_);
    if (backBufferDc_) DeleteDC(backBufferDc_);
    backBufferDc_ = nullptr;
    backBufferBitmap_ = nullptr;
    oldBackBufferBitmap_ = nullptr;
    backBufferWidth_ = 0;
    backBufferHeight_ = 0;
}

void RgbPreview::EnsureBackBuffer(HDC referenceDc, int width, int height) {
    if (backBufferDc_ && backBufferWidth_ == width && backBufferHeight_ == height) return;
    DestroyBackBuffer();
    if (width <= 0 || height <= 0) return;
    backBufferDc_ = CreateCompatibleDC(referenceDc);
    backBufferBitmap_ = CreateCompatibleBitmap(referenceDc, width, height);
    if (!backBufferDc_ || !backBufferBitmap_) {
        DestroyBackBuffer();
        return;
    }
    oldBackBufferBitmap_ = SelectObject(backBufferDc_, backBufferBitmap_);
    backBufferWidth_ = width;
    backBufferHeight_ = height;
}

bool RgbPreview::DrawActionButton(const DRAWITEMSTRUCT& item) const {
    if (item.CtlID != StartButtonId && item.CtlID != StopButtonId) return false;
    const bool enabled = IsWindowEnabled(item.hwndItem) != FALSE;
    const bool pressed = (item.itemState & ODS_SELECTED) != 0;
    COLORREF color = RGB(174, 180, 188);
    if (enabled && item.CtlID == StartButtonId)
        color = pressed ? RGB(28, 105, 66) : RGB(34, 139, 91);
    else if (enabled)
        color = pressed ? RGB(158, 39, 47) : RGB(205, 55, 64);

    HBRUSH brush = CreateSolidBrush(color);
    HPEN pen = CreatePen(PS_SOLID, 1, color);
    HGDIOBJ oldBrush = SelectObject(item.hDC, brush);
    HGDIOBJ oldPen = SelectObject(item.hDC, pen);
    RoundRect(item.hDC, item.rcItem.left, item.rcItem.top,
        item.rcItem.right, item.rcItem.bottom, 8, 8);
    SelectObject(item.hDC, oldPen);
    SelectObject(item.hDC, oldBrush);
    DeleteObject(pen);
    DeleteObject(brush);

    wchar_t text[64]{};
    GetWindowTextW(item.hwndItem, text, static_cast<int>(std::size(text)));
    HFONT oldFont = static_cast<HFONT>(SelectObject(item.hDC, uiFont_));
    SetBkMode(item.hDC, TRANSPARENT);
    SetTextColor(item.hDC, RGB(255, 255, 255));
    RECT textRect = item.rcItem;
    DrawTextW(item.hDC, text, -1, &textRect, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
    SelectObject(item.hDC, oldFont);
    if (item.itemState & ODS_FOCUS) {
        RECT focus = item.rcItem;
        InflateRect(&focus, -4, -4);
        DrawFocusRect(item.hDC, &focus);
    }
    return true;
}

void RgbPreview::Paint(HDC dc, const RECT& client) {
    RECT sidebar{0, 0, std::min(client.right, static_cast<LONG>(SidebarWidth)), client.bottom};
    FillRect(dc, &sidebar, toolbarBrush_);
    const int statusTop = std::max(506L, client.bottom - 222L);
    RECT statusCard{16, statusTop - 8, SidebarWidth - 16, statusTop + 70};
    HBRUSH cardBrush = CreateSolidBrush(StatusColor);
    HPEN cardPen = CreatePen(PS_SOLID, 1, RGB(218, 224, 231));
    HGDIOBJ oldCardBrush = SelectObject(dc, cardBrush);
    HGDIOBJ oldCardPen = SelectObject(dc, cardPen);
    RoundRect(dc, statusCard.left, statusCard.top, statusCard.right, statusCard.bottom, 10, 10);
    SelectObject(dc, oldCardPen);
    SelectObject(dc, oldCardBrush);
    DeleteObject(cardPen);
    DeleteObject(cardBrush);
    HPEN separator = CreatePen(PS_SOLID, 1, RGB(214, 220, 228));
    HGDIOBJ oldSeparator = SelectObject(dc, separator);
    MoveToEx(dc, SidebarWidth - 1, 0, nullptr);
    LineTo(dc, SidebarWidth - 1, client.bottom);
    SelectObject(dc, oldSeparator);
    DeleteObject(separator);

    const RECT preview = GetPreviewRect(client);
    const int cw = preview.right - preview.left;
    const int ch = preview.bottom - preview.top;
    EnsureBackBuffer(dc, cw, ch);
    if (!backBufferDc_) {
        FillRect(dc, &preview, static_cast<HBRUSH>(GetStockObject(BLACK_BRUSH)));
        return;
    }
    RECT bufferRect{0, 0, cw, ch};
    HBRUSH previewBackground = CreateSolidBrush(RGB(12, 17, 24));
    FillRect(backBufferDc_, &bufferRect, previewBackground);
    DeleteObject(previewBackground);

    if (frame_.bgra.empty()) {
        SetBkMode(backBufferDc_, TRANSPARENT);
        SetTextColor(backBufferDc_, RGB(148, 163, 184));
        HFONT oldFont = static_cast<HFONT>(SelectObject(backBufferDc_, uiFont_));
        DrawTextW(backBufferDc_, L"等待相机画面…", -1, &bufferRect,
            DT_CENTER | DT_VCENTER | DT_SINGLELINE);
        SelectObject(backBufferDc_, oldFont);
        BitBlt(dc, preview.left, preview.top, cw, ch, backBufferDc_, 0, 0, SRCCOPY);
        return;
    }

    const float scale = std::min(float(cw) / frame_.width, float(ch) / frame_.height);
    const int dw = int(frame_.width * scale), dh = int(frame_.height * scale);
    const int ox = (cw - dw) / 2, oy = (ch - dh) / 2;
    BITMAPINFO bi{};
    bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER); bi.bmiHeader.biWidth = frame_.width;
    bi.bmiHeader.biHeight = -frame_.height; bi.bmiHeader.biPlanes = 1;
    bi.bmiHeader.biBitCount = 32; bi.bmiHeader.biCompression = BI_RGB;
    SetStretchBltMode(backBufferDc_, HALFTONE);
    SetBrushOrgEx(backBufferDc_, 0, 0, nullptr);
    StretchDIBits(backBufferDc_, ox, oy, dw, dh, 0, 0, frame_.width, frame_.height,
        frame_.bgra.data(), &bi, DIB_RGB_COLORS, SRCCOPY);
    SetBkMode(backBufferDc_, TRANSPARENT);
    for (const auto& body : frame_.bodies) {
        const COLORREF color = Colors[body.id % Colors.size()];
        HPEN pen = CreatePen(PS_SOLID, 3, color); HGDIOBJ oldPen = SelectObject(backBufferDc_, pen);
        HBRUSH brush = CreateSolidBrush(color); HGDIOBJ oldBrush = SelectObject(backBufferDc_, brush);
        auto point = [&](const JointResult& j) { return POINT{ox + LONG(j.rgbPixel.xy.x * scale), oy + LONG(j.rgbPixel.xy.y * scale)}; };
        for (const auto& bone : Bones) {
            const auto& a = body.joints[bone.first]; const auto& b = body.joints[bone.second];
            if (!a.rgbPixelValid || !b.rgbPixelValid || a.confidence < K4ABT_JOINT_CONFIDENCE_LOW || b.confidence < K4ABT_JOINT_CONFIDENCE_LOW) continue;
            const auto p1 = point(a), p2 = point(b); MoveToEx(backBufferDc_, p1.x, p1.y, nullptr); LineTo(backBufferDc_, p2.x, p2.y);
        }
        for (const auto& joint : body.joints) if (joint.rgbPixelValid && joint.confidence >= K4ABT_JOINT_CONFIDENCE_LOW) {
            const auto p = point(joint); Ellipse(backBufferDc_, p.x - 4, p.y - 4, p.x + 4, p.y + 4);
        }
        const auto& head = body.joints[K4ABT_JOINT_HEAD];
        if (head.rgbPixelValid) {
            const auto p = point(head); const std::wstring label = L"Body ID: " + std::to_wstring(body.id);
            SetTextColor(backBufferDc_, color); TextOutW(backBufferDc_, p.x + 8, p.y - 24, label.c_str(), static_cast<int>(label.size()));
        }
        SelectObject(backBufferDc_, oldBrush); DeleteObject(brush);
        SelectObject(backBufferDc_, oldPen); DeleteObject(pen);
    }
    BitBlt(dc, preview.left, preview.top, cw, ch, backBufferDc_, 0, 0, SRCCOPY);
}
