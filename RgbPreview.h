#pragma once

#include <windows.h>
#include "FemtoBodyTracker.h"

class RgbPreview {
public:
    ~RgbPreview();
    void Create();
    bool ProcessMessages();
    void Show(RgbBodyFrame frame);
private:
    static LRESULT CALLBACK WndProc(HWND, UINT, WPARAM, LPARAM);
    void Paint(HDC dc, const RECT& client);
    HWND window_ = nullptr;
    RgbBodyFrame frame_;
};
