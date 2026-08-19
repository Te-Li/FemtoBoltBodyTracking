#include "SessionRecorder.h"

#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <wrl/client.h>

#include <chrono>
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
    }
    const auto json = SessionRecorder::SerializeBodiesJson({body});
    Require(json.find("{\"id\":42,\"joints\":[") == 1, "Body ID is missing");
    Require(Count(json, "\"confidence\":") == K4ABT_JOINT_COUNT,
        "JSON does not contain all joints");
    Require(json.find("\"x_mm\":0.125") != std::string::npos, "Coordinate precision is wrong");
    body.joints[0].positionMm.xyz.x = std::numeric_limits<float>::quiet_NaN();
    const auto nonFinite = SessionRecorder::SerializeBodiesJson({body});
    Require(nonFinite.find("\"x_mm\":null") != std::string::npos,
        "Non-finite coordinates must remain valid JSON");
    const auto multiple = SessionRecorder::SerializeBodiesJson({body, body});
    Require(Count(multiple, "\"confidence\":") == K4ABT_JOINT_COUNT * 2,
        "Multiple bodies were not fully serialized");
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
        if (argc > 1 && std::string(argv[1]) == "--mp4") TestSyntheticMp4();
        std::cout << "Recorder tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Recorder test failed: " << error.what() << '\n';
        return 1;
    }
}
