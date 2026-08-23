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
Press F5 to debug; an RGB window with body IDs, joints, bones, and recording
controls opens.

The displayed and recorded body ID is stabilized by an application-level re-ID
layer. When the SDK briefly loses a person or assigns a new tracking ID, a body
that reappears within two seconds and 750 mm of its last torso position keeps the
same ID. Long absences and ambiguous multi-person occlusions can still create a
new ID.

## Recording

The native Windows UI places recording controls in a vertical sidebar and the
16:9 camera preview on the right. It provides an output-folder picker, a custom
session-name field, start/stop buttons, and editable global hotkeys. The
defaults are `Ctrl+Alt+F9` to start and `Ctrl+Alt+F10` to stop. Settings are stored in
`%LOCALAPPDATA%/FemtoBoltRgbJointDemo/settings.ini` and are restored at the
next launch.
Either hotkey, or both hotkeys, may be cleared and saved as disabled. Only two
identical enabled hotkeys are rejected.
Global shortcuts use background Windows Raw Input. A key such as `1` still
reaches the active input field in other applications while this program receives
an asynchronous copy and triggers recording. Holding a shortcut does not
repeatedly trigger it.

Each recording creates a matching pair named
`<custom-name>_YYYYMMDD_HHMMSS.csv` and `.mp4`, for example
`walk_test_20260819_153000.mp4`. Characters forbidden in Windows file names
are replaced with underscores; a blank name falls back to `session`. The video is
H.264, 1280x720, 15 FPS, 2 Mbps, with body IDs, joints, and bones burned into
the image. It has no audio and uses Windows Media Foundation, so FFmpeg and
OpenCV are not required.

The CSV header is:

```text
device_timestamp_us,unix_timestamp_ms,bodies_json
```

There is one row for every tracked RGB frame, including frames with no bodies.
`bodies_json` is a quoted JSON array. Every body contains its tracking `id`
and all 32 joints. Every joint contains `id`, `parent_id`, global `x_mm`, `y_mm`,
`z_mm`, parent-frame `local_x_mm`, `local_y_mm`, `local_z_mm`, global quaternion
`orientation_w/x/y/z`, local quaternion `local_orientation_w/x/y/z`, and the
numeric SDK `confidence` value. PELVIS uses `parent_id=-1` and all-zero local
position/orientation values. Video frames use the device timestamp as their
time base, while the Unix timestamp records when the host received the frame.

## Tests

Configure with `BUILD_TESTING=ON` (the default), build, then run:

```powershell
ctest --test-dir build-recording -C Debug --output-on-failure
```

The tests verify the stable JSON/CSV shape and create a short synthetic MP4 to
exercise the installed Windows H.264 encoder without requiring a camera.
