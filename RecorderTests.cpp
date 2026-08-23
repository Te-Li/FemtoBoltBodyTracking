#include "SessionRecorder.h"
#include "BodyReIdentifier.h"
#include "RgbPreview.h"

#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <wrl/client.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>

namespace {
using Microsoft::WRL::ComPtr;

struct TestDirectoryCleanup {
    std::filesystem::path directory;
    ~TestDirectoryCleanup() {
        std::error_code ignored;
        if (!std::filesystem::is_directory(directory, ignored)) return;
        for (const auto& entry : std::filesystem::directory_iterator(directory, ignored))
            if (entry.is_regular_file(ignored)) std::filesystem::remove(entry.path(), ignored);
        std::filesystem::remove(directory, ignored);
    }
};

void Require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

size_t Count(const std::string& text, const std::string& needle) {
    size_t count = 0, position = 0;
    while ((position = text.find(needle, position)) != std::string::npos) {
        ++count;
        position += needle.size();
    }
    return count;
}

void TestSerialization() {
    Require(SessionRecorder::SanitizeSessionName(L"  动作:A/01. ") == L"动作_A_01",
        "Session name sanitization is wrong");
    Require(SessionRecorder::SanitizeSessionName(L"CON") == L"_CON",
        "Reserved Windows file name was not protected");
    Require(SessionRecorder::SanitizeSessionName(L"COM1.txt") == L"_COM1.txt",
        "Reserved Windows file name with an extension was not protected");
    Require(SessionRecorder::SanitizeSessionName(L"   ") == L"session",
        "Blank session name fallback is wrong");
    Require(SessionRecorder::SerializeBodiesJson({}) == "[]", "Empty body JSON is invalid");
    BodyResult body{};
    body.id = 42;
    for (int index = 0; index < K4ABT_JOINT_COUNT; ++index) {
        body.joints[index].positionMm.xyz.x = index + 0.125f;
        body.joints[index].positionMm.xyz.y = index + 0.25f;
        body.joints[index].positionMm.xyz.z = index + 0.5f;
        body.joints[index].confidence = K4ABT_JOINT_CONFIDENCE_MEDIUM;
        body.joints[index].orientation.wxyz.w = 1.0f;
    }
    PopulateJointLocalTransforms(body);
    const auto json = SessionRecorder::SerializeBodiesJson({body});
    Require(json.find("{\"id\":42,\"joints\":[") == 1, "Body ID is missing");
    Require(Count(json, "\"confidence\":") == K4ABT_JOINT_COUNT,
        "JSON does not contain all joints");
    Require(Count(json, "\"parent_id\":") == K4ABT_JOINT_COUNT,
        "JSON does not contain a parent ID for every joint");
    Require(Count(json, "\"orientation_w\":") == K4ABT_JOINT_COUNT,
        "JSON does not contain every global orientation");
    Require(Count(json, "\"local_orientation_w\":") == K4ABT_JOINT_COUNT,
        "JSON does not contain every local orientation");
    Require(json.find("{\"id\":0,\"parent_id\":-1,\"x_mm\":0.125,\"y_mm\":0.250,"
        "\"z_mm\":0.500,\"local_x_mm\":0.000,\"local_y_mm\":0.000,\"local_z_mm\":0.000,"
        "\"orientation_w\":1.000,\"orientation_x\":0.000,\"orientation_y\":0.000,"
        "\"orientation_z\":0.000,\"local_orientation_w\":0.000") != std::string::npos,
        "PELVIS parent or zero local transform is wrong");
    Require(json.find("{\"id\":1,\"parent_id\":0") != std::string::npos,
        "SPINE_NAVEL parent is wrong");
    Require(json.find("\"x_mm\":0.125") != std::string::npos, "Coordinate precision is wrong");
    body.joints[0].positionMm.xyz.x = std::numeric_limits<float>::quiet_NaN();
    const auto nonFinite = SessionRecorder::SerializeBodiesJson({body});
    Require(nonFinite.find("\"x_mm\":null") != std::string::npos,
        "Non-finite coordinates must remain valid JSON");
    const auto multiple = SessionRecorder::SerializeBodiesJson({body, body});
    Require(Count(multiple, "\"confidence\":") == K4ABT_JOINT_COUNT * 2,
        "Multiple bodies were not fully serialized");
}

void TestLocalTransforms() {
    BodyResult body{};
    body.joints[K4ABT_JOINT_PELVIS].orientation.wxyz.w = 0.70710678f;
    body.joints[K4ABT_JOINT_PELVIS].orientation.wxyz.z = 0.70710678f;
    body.joints[K4ABT_JOINT_SPINE_NAVEL].positionMm.xyz.y = 100.0f;
    body.joints[K4ABT_JOINT_SPINE_NAVEL].orientation =
        body.joints[K4ABT_JOINT_PELVIS].orientation;
    PopulateJointLocalTransforms(body);
    const auto& pelvis = body.joints[K4ABT_JOINT_PELVIS];
    Require(pelvis.parentId == -1 && pelvis.localPositionMm.xyz.x == 0.0f &&
        pelvis.localOrientation.wxyz.w == 0.0f, "PELVIS local transform must be zero");
    const auto& spine = body.joints[K4ABT_JOINT_SPINE_NAVEL];
    Require(spine.parentId == K4ABT_JOINT_PELVIS, "Local transform parent ID is wrong");
    Require(std::abs(spine.localPositionMm.xyz.x - 100.0f) < 0.01f &&
        std::abs(spine.localPositionMm.xyz.y) < 0.01f,
        "Position was not rotated into the parent coordinate frame");
    Require(std::abs(spine.localOrientation.wxyz.w - 1.0f) < 0.001f &&
        std::abs(spine.localOrientation.wxyz.x) < 0.001f &&
        std::abs(spine.localOrientation.wxyz.y) < 0.001f &&
        std::abs(spine.localOrientation.wxyz.z) < 0.001f,
        "Equal global orientations should produce an identity local orientation");
}

void TestHotkeyValidation() {
    const HotkeyBinding none{};
    const HotkeyBinding start{MOD_CONTROL | MOD_ALT, VK_F9};
    const HotkeyBinding stop{MOD_CONTROL | MOD_ALT, VK_F10};
    Require(AreHotkeysCompatible(none, none), "Both hotkeys should be allowed to be disabled");
    Require(AreHotkeysCompatible(start, none), "Only the start hotkey should be allowed");
    Require(AreHotkeysCompatible(none, stop), "Only the stop hotkey should be allowed");
    Require(AreHotkeysCompatible(start, stop), "Different hotkeys should be accepted");
    Require(!AreHotkeysCompatible(start, start), "Duplicate enabled hotkeys should be rejected");
    Require(IsHotkeyMatch(start, VK_F9, MOD_CONTROL | MOD_ALT), "Exact hotkey should match");
    Require(!IsHotkeyMatch(start, VK_F9, MOD_CONTROL), "Missing modifier should not match");
    Require(!IsHotkeyMatch(start, VK_F9, MOD_CONTROL | MOD_ALT | MOD_SHIFT),
        "Extra modifier should not match");
    Require(IsHotkeyMatch({0, '1'}, '1', 0), "A non-exclusive single-key shortcut should match");
}

BodyResult MakeBody(uint32_t sdkId, float xMm) {
    BodyResult body{};
    body.id = sdkId;
    body.joints[K4ABT_JOINT_PELVIS].positionMm.xyz.x = xMm;
    body.joints[K4ABT_JOINT_PELVIS].positionMm.xyz.z = 2000.0f;
    body.joints[K4ABT_JOINT_PELVIS].confidence = K4ABT_JOINT_CONFIDENCE_HIGH;
    return body;
}

void TestReIdentification() {
    BodyReIdentifier reIdentifier({1'000'000, 500.0f});
    std::vector<BodyResult> bodies{MakeBody(100, 0.0f), MakeBody(200, 1500.0f)};
    reIdentifier.Apply(1'000'000, bodies);
    const uint32_t firstId = bodies[0].id;
    const uint32_t secondId = bodies[1].id;
    Require(firstId != secondId, "Different bodies received the same stable ID");

    bodies.clear();
    reIdentifier.Apply(1'033'333, bodies);
    bodies = {MakeBody(999, 40.0f), MakeBody(200, 1490.0f)};
    reIdentifier.Apply(1'066'666, bodies);
    Require(bodies[0].id == firstId, "A body did not recover its ID after one missed frame");
    Require(bodies[1].id == secondId, "An uninterrupted SDK ID was not preserved");

    bodies.clear();
    reIdentifier.Apply(2'200'000, bodies);
    bodies = {MakeBody(1000, 45.0f)};
    reIdentifier.Apply(2'233'333, bodies);
    Require(bodies[0].id != firstId, "An expired body incorrectly recovered an old ID");
}

void InspectMp4(const std::filesystem::path& path, const RecordingProfile& profile) {
    Require(SUCCEEDED(MFStartup(MF_VERSION)), "MFStartup failed while inspecting MP4");
    ComPtr<IMFSourceReader> reader;
    const HRESULT open = MFCreateSourceReaderFromURL(path.c_str(), nullptr, &reader);
    if (FAILED(open)) {
        reader.Reset();
        MFShutdown();
        throw std::runtime_error("Synthetic MP4 cannot be opened by Media Foundation");
    }
    ComPtr<IMFMediaType> type;
    const HRESULT getType = reader->GetNativeMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0, &type);
    if (FAILED(getType)) {
        type.Reset();
        reader.Reset();
        MFShutdown();
        throw std::runtime_error("Synthetic MP4 video stream is missing");
    }
    UINT32 width = 0, height = 0, numerator = 0, denominator = 0;
    GUID subtype{};
    const bool valid = SUCCEEDED(type->GetGUID(MF_MT_SUBTYPE, &subtype)) && subtype == MFVideoFormat_H264 &&
        SUCCEEDED(MFGetAttributeSize(type.Get(), MF_MT_FRAME_SIZE, &width, &height)) &&
        SUCCEEDED(MFGetAttributeRatio(type.Get(), MF_MT_FRAME_RATE, &numerator, &denominator));
    type.Reset();
    reader.Reset();
    MFShutdown();
    Require(valid, "Synthetic MP4 is not an H.264 video");
    Require(width == profile.width && height == profile.height, "Synthetic MP4 dimensions are wrong");
    Require(denominator != 0 && numerator / denominator == profile.framesPerSecond,
        "Synthetic MP4 frame rate is wrong");
}

void TestSyntheticMp4() {
    const auto token = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto directory = std::filesystem::temp_directory_path() /
        (L"FemtoRecorderTest_" + std::to_wstring(token));
    TestDirectoryCleanup cleanup{directory};
    SessionRecorder recorder;
    RecordingProfile profile{320, 240, 15, 300'000};
    recorder.Start(directory, profile);
    RgbBodyFrame lastFrame;
    for (uint64_t index = 0; index < 20; ++index) {
        RgbBodyFrame frame;
        frame.deviceTimestampUs = 1'000'000 + index * 66'667;
        frame.unixTimestampMs = 1'800'000'000'000ll + static_cast<int64_t>(index * 67);
        frame.width = 320;
        frame.height = 240;
        frame.strideBytes = 1280;
        frame.bgra.resize(static_cast<size_t>(frame.strideBytes) * frame.height);
        for (int y = 0; y < frame.height; ++y) {
            for (int x = 0; x < frame.width; ++x) {
                const size_t p = static_cast<size_t>(y) * frame.strideBytes + x * 4;
                frame.bgra[p + 0] = static_cast<uint8_t>(x % 256);
                frame.bgra[p + 1] = static_cast<uint8_t>(y % 256);
                frame.bgra[p + 2] = static_cast<uint8_t>((index * 10) % 256);
                frame.bgra[p + 3] = 255;
            }
        }
        recorder.RecordFrame(frame);
        lastFrame = std::move(frame);
    }
    recorder.Stop();
    const auto stats = recorder.GetStats();
    Require(stats.lastError.empty(), stats.lastError.c_str());
    Require(stats.csvFrames == 20, "CSV frame count is wrong");
    Require(stats.videoFrames > 0, "No video frames were encoded");
    Require(stats.videoFrames + stats.droppedVideoFrames == 20,
        "Video queue did not account for every selected frame");
    Require(std::filesystem::file_size(stats.videoPath) > 1024, "MP4 output is too small");
    InspectMp4(stats.videoPath, profile);
    std::ifstream csv(stats.csvPath, std::ios::binary);
    const std::string contents((std::istreambuf_iterator<char>(csv)), {});
    Require(Count(contents, "\r\n") == 21, "CSV row count is wrong");

    SessionRecorder second;
    second.Start(directory, profile, L"动作:A/01");
    second.RecordFrame(lastFrame);
    second.Stop();
    const auto secondStats = second.GetStats();
    Require(secondStats.lastError.empty(), secondStats.lastError.c_str());
    Require(secondStats.csvPath != stats.csvPath && secondStats.videoPath != stats.videoPath,
        "A repeated recording overwrote an existing session");
    Require(secondStats.videoPath.filename().wstring().rfind(L"动作_A_01_", 0) == 0,
        "Custom session name was not applied to the output file");
    Require(std::filesystem::exists(stats.csvPath) && std::filesystem::exists(stats.videoPath),
        "The first session was overwritten");
}
}

int main(int argc, char** argv) {
    try {
        TestSerialization();
        TestLocalTransforms();
        TestHotkeyValidation();
        TestReIdentification();
        if (argc > 1 && std::string(argv[1]) == "--mp4") TestSyntheticMp4();
        std::cout << "Recorder tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Recorder test failed: " << error.what() << '\n';
        return 1;
    }
}
