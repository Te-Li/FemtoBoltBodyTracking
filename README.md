# Femto Bolt RGB Joint Demo

A standalone Windows x64 C++17 project. It has no dependency on the Azure
Kinect Samples helper libraries and does not require OpenCV. Femto Bolt MJPEG
color frames are decoded with the Windows Imaging Component built into Windows.

## Public API

Call `FemtoBodyTracker::Start()`, then call `Update()` from the capture thread.
Query the latest 3D position from any consumer thread:

```cpp
k4a_float3_t positionMm{};
if (tracker.GetJointPosition(
        bodyId, K4ABT_JOINT_WRIST_RIGHT, positionMm)) {
    // positionMm.xyz.x/y/z
}
```

Coordinates are millimetres in the depth-camera coordinate system. The RGB
preview is optional debug UI; business code only needs `FemtoBodyTracker`.

The ONNX model is loaded explicitly from `K4ABT_MODEL_FILE` (by default the
Body Tracking SDK `tools` directory). Keep this path ASCII-only: K4ABT 1.1.2
cannot reliably resolve a model beside an executable whose path contains
Chinese characters.

Official joint ID/name list:
https://microsoft.github.io/Azure-Kinect-Body-Tracking/release/1.1.x/k4abttypes_8h_source.html

## Visual Studio debug

```powershell
cmake -S . -B build -A x64
cmake --build build --config Debug
```

Open `build/FemtoBoltRgbJointDemo.slnx`. The startup project is already set.
Press F5 to debug; an RGB window with body IDs, joints, and bones opens.
