#pragma once

#include "FemtoBodyTracker.h"

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>

enum class RecorderState { Idle, Starting, Recording, Stopping };

struct RecordingProfile {
    uint32_t width = 1280;
    uint32_t height = 720;
    uint32_t framesPerSecond = 15;
    uint32_t bitrate = 2'000'000;
};

struct RecordingStats {
    RecorderState state = RecorderState::Idle;
    uint64_t csvFrames = 0;
    uint64_t videoFrames = 0;
    uint64_t droppedVideoFrames = 0;
    uint64_t elapsedMs = 0;
    std::filesystem::path csvPath;
    std::filesystem::path videoPath;
    std::string lastError;
};

class SessionRecorder {
public:
    SessionRecorder();
    ~SessionRecorder();
    SessionRecorder(const SessionRecorder&) = delete;
    SessionRecorder& operator=(const SessionRecorder&) = delete;

    void Start(const std::filesystem::path& outputDirectory,
        const RecordingProfile& profile = {},
        const std::wstring& customName = L"session");
    void RecordFrame(const RgbBodyFrame& frame);
    void Stop() noexcept;
    RecordingStats GetStats() const;
    RecorderState GetState() const;

    static std::string SerializeBodiesJson(const std::vector<BodyResult>& bodies);
    static std::wstring SanitizeSessionName(const std::wstring& customName);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
