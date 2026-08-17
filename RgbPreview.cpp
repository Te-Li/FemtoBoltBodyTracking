#include "RgbPreview.h"
#include "JointDefinitions.h"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <string>
#include <utility>

namespace {
constexpr wchar_t ClassName[] = L"FemtoBoltRgbJointPreview";
constexpr std::array<COLORREF, 8> Colors = {
    RGB(0,255,255), RGB(255,165,0), RGB(0,255,0), RGB(255,0,255),
    RGB(255,80,80), RGB(80,160,255), RGB(255,255,0), RGB(160,80,255)};
}

RgbPreview::~RgbPreview() { if (window_) DestroyWindow(window_); }

void RgbPreview::Create() {
    WNDCLASSW wc{};
    wc.lpfnWndProc = WndProc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.lpszClassName = ClassName;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.hbrBackground = static_cast<HBRUSH>(GetStockObject(BLACK_BRUSH));
    RegisterClassW(&wc);
    window_ = CreateWindowExW(0, ClassName, L"Femto Bolt RGB + Body Joints (ESC closes)",
        WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT, 1280, 760,
        nullptr, nullptr, wc.hInstance, this);
    if (!window_) throw std::runtime_error("Cannot create preview window");
    ShowWindow(window_, SW_SHOW);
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
    InvalidateRect(window_, nullptr, FALSE);
}

LRESULT CALLBACK RgbPreview::WndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    auto self = reinterpret_cast<RgbPreview*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
    if (msg == WM_NCCREATE) {
        self = static_cast<RgbPreview*>(reinterpret_cast<CREATESTRUCTW*>(lp)->lpCreateParams);
        self->window_ = hwnd;
        SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(self));
    }
    if (msg == WM_KEYDOWN && wp == VK_ESCAPE) { DestroyWindow(hwnd); return 0; }
    if (msg == WM_DESTROY) { if (self) self->window_ = nullptr; PostQuitMessage(0); return 0; }
    if (msg == WM_PAINT && self) {
        PAINTSTRUCT ps{}; HDC dc = BeginPaint(hwnd, &ps); RECT rc{}; GetClientRect(hwnd, &rc);
        self->Paint(dc, rc); EndPaint(hwnd, &ps); return 0;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

void RgbPreview::Paint(HDC dc, const RECT& client) {
    if (frame_.bgra.empty()) return;
    const int cw = client.right, ch = client.bottom;
    const float scale = std::min(float(cw) / frame_.width, float(ch) / frame_.height);
    const int dw = int(frame_.width * scale), dh = int(frame_.height * scale);
    const int ox = (cw - dw) / 2, oy = (ch - dh) / 2;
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
        HPEN pen = CreatePen(PS_SOLID, 3, color); auto oldPen = SelectObject(dc, pen);
        HBRUSH brush = CreateSolidBrush(color); auto oldBrush = SelectObject(dc, brush);
        auto point = [&](const JointResult& j) { return POINT{ox + LONG(j.rgbPixel.xy.x * scale), oy + LONG(j.rgbPixel.xy.y * scale)}; };
        for (const auto& bone : Bones) {
            const auto& a = body.joints[bone.first]; const auto& b = body.joints[bone.second];
            if (!a.rgbPixelValid || !b.rgbPixelValid || a.confidence < K4ABT_JOINT_CONFIDENCE_LOW || b.confidence < K4ABT_JOINT_CONFIDENCE_LOW) continue;
            const auto p1 = point(a), p2 = point(b); MoveToEx(dc, p1.x, p1.y, nullptr); LineTo(dc, p2.x, p2.y);
        }
        for (const auto& joint : body.joints) if (joint.rgbPixelValid && joint.confidence >= K4ABT_JOINT_CONFIDENCE_LOW) {
            const auto p = point(joint); Ellipse(dc, p.x-4, p.y-4, p.x+4, p.y+4);
        }
        const auto& head = body.joints[K4ABT_JOINT_HEAD];
        if (head.rgbPixelValid) {
            const auto p = point(head); const std::wstring label = L"Body ID: " + std::to_wstring(body.id);
            SetTextColor(dc, color); TextOutW(dc, p.x+8, p.y-24, label.c_str(), int(label.size()));
        }
        SelectObject(dc, oldBrush); DeleteObject(brush); SelectObject(dc, oldPen); DeleteObject(pen);
    }
}
