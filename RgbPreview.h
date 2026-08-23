#pragma once

#include <windows.h>
#include "FemtoBodyTracker.h"

#include <filesystem>
#include <string>

struct HotkeyBinding {
    UINT modifiers = 0;
    UINT virtualKey = 0;
    bool operator==(const HotkeyBinding& other) const {
        return modifiers == other.modifiers && virtualKey == other.virtualKey;
    }
};

inline bool AreHotkeysCompatible(const HotkeyBinding& start, const HotkeyBinding& stop) {
    return !start.virtualKey || !stop.virtualKey || !(start == stop);
}

inline bool IsHotkeyMatch(const HotkeyBinding& binding, UINT virtualKey, UINT modifiers) {
    return binding.virtualKey != 0 && binding.virtualKey == virtualKey &&
        binding.modifiers == modifiers;
}

enum class PreviewCommand { None, StartRecording, StopRecording };

class RgbPreview {
public:
    ~RgbPreview();
    void Create();
    bool ProcessMessages();
    void Show(RgbBodyFrame frame);
    bool ConsumeCommand(PreviewCommand& command);
    std::filesystem::path GetOutputDirectory() const;
    std::wstring GetCustomName() const;
    void SetRecording(bool recording);
    void SetStatus(const std::wstring& status);
    void ShowError(const std::wstring& message);

private:
    static LRESULT CALLBACK WndProc(HWND, UINT, WPARAM, LPARAM);
    UINT CurrentKeyboardModifiers() const;
    void HandleRawKeyboardInput(HRAWINPUT inputHandle);
    void UnregisterRawKeyboardInput();
    void Paint(HDC dc, const RECT& client);
    RECT GetPreviewRect(const RECT& client) const;
    void EnsureBackBuffer(HDC referenceDc, int width, int height);
    void DestroyBackBuffer();
    bool DrawActionButton(const DRAWITEMSTRUCT& item) const;
    void CreateControls();
    void LayoutControls(int width, int height);
    void BrowseForOutputDirectory();
    bool RegisterConfiguredHotkeys(const HotkeyBinding& start, const HotkeyBinding& stop);
    void ApplyHotkeyControls();
    void LoadSettings();
    void SaveSettings() const;
    void QueueCommand(PreviewCommand command);
    static WORD ToHotkeyControl(const HotkeyBinding& binding);
    static HotkeyBinding FromHotkeyControl(WORD value);

    HWND window_ = nullptr;
    HWND titleLabel_ = nullptr;
    HWND subtitleLabel_ = nullptr;
    HWND recordingBadge_ = nullptr;
    HWND pathLabel_ = nullptr;
    HWND nameLabel_ = nullptr;
    HWND startHotkeyLabel_ = nullptr;
    HWND stopHotkeyLabel_ = nullptr;
    HWND pathEdit_ = nullptr;
    HWND nameEdit_ = nullptr;
    HWND browseButton_ = nullptr;
    HWND startButton_ = nullptr;
    HWND stopButton_ = nullptr;
    HWND startHotkey_ = nullptr;
    HWND stopHotkey_ = nullptr;
    HWND applyHotkeysButton_ = nullptr;
    HWND statusLabel_ = nullptr;
    HFONT uiFont_ = nullptr;
    HFONT titleFont_ = nullptr;
    HFONT smallFont_ = nullptr;
    HBRUSH toolbarBrush_ = nullptr;
    HBRUSH statusBrush_ = nullptr;
    HDC backBufferDc_ = nullptr;
    HBITMAP backBufferBitmap_ = nullptr;
    HGDIOBJ oldBackBufferBitmap_ = nullptr;
    int backBufferWidth_ = 0;
    int backBufferHeight_ = 0;
    RgbBodyFrame frame_;
    std::filesystem::path outputDirectory_;
    std::filesystem::path settingsPath_;
    std::wstring customName_ = L"session";
    HotkeyBinding startBinding_{MOD_CONTROL | MOD_ALT, VK_F9};
    HotkeyBinding stopBinding_{MOD_CONTROL | MOD_ALT, VK_F10};
    PreviewCommand pendingCommand_ = PreviewCommand::None;
    bool recording_ = false;
    bool closePending_ = false;
    bool rawKeyboardRegistered_ = false;
};
