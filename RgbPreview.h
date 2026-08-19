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

enum class PreviewCommand { None, StartRecording, StopRecording };

class RgbPreview {
public:
    ~RgbPreview();
    void Create();
    bool ProcessMessages();
    void Show(RgbBodyFrame frame);
    bool ConsumeCommand(PreviewCommand& command);
    std::filesystem::path GetOutputDirectory() const;
    void SetRecording(bool recording);
    void SetStatus(const std::wstring& status);
    void ShowError(const std::wstring& message);

private:
    static LRESULT CALLBACK WndProc(HWND, UINT, WPARAM, LPARAM);
    void Paint(HDC dc, const RECT& client);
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
    HWND pathLabel_ = nullptr;
    HWND startHotkeyLabel_ = nullptr;
    HWND stopHotkeyLabel_ = nullptr;
    HWND pathEdit_ = nullptr;
    HWND browseButton_ = nullptr;
    HWND startButton_ = nullptr;
    HWND stopButton_ = nullptr;
    HWND startHotkey_ = nullptr;
    HWND stopHotkey_ = nullptr;
    HWND applyHotkeysButton_ = nullptr;
    HWND statusLabel_ = nullptr;
    RgbBodyFrame frame_;
    std::filesystem::path outputDirectory_;
    std::filesystem::path settingsPath_;
    HotkeyBinding startBinding_{MOD_CONTROL | MOD_ALT, VK_F9};
    HotkeyBinding stopBinding_{MOD_CONTROL | MOD_ALT, VK_F10};
    PreviewCommand pendingCommand_ = PreviewCommand::None;
    bool recording_ = false;
    bool closePending_ = false;
    bool hotkeysRegistered_ = false;
};
