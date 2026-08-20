#include "SessionRecorder.h"
#include "JointDefinitions.h"

#include <windows.h>
#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <wrl/client.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <locale>
#include <mutex>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <cwctype>

using Microsoft::WRL::ComPtr;

namespace {
constexpr size_t MaxVideoQueueSize = 4;
constexpr std::array<COLORREF, 8> BodyColors = {
    RGB(0, 255, 255), RGB(255, 165, 0), RGB(0, 255, 0), RGB(255, 0, 255),
    RGB(255, 80, 80), RGB(80, 160, 255), RGB(255, 255, 0), RGB(160, 80, 255)};

void CheckHr(HRESULT result, const char* operation) {
    if (SUCCEEDED(result)) return;
    std::ostringstream message;
    message << operation << " failed (HRESULT 0x" << std::hex
            << static_cast<unsigned long>(result) << ')';
    throw std::runtime_error(message.str());
}

std::wstring SessionStem() {
    SYSTEMTIME value{};
    GetLocalTime(&value);
    wchar_t buffer[64]{};
    swprintf_s(buffer, L"%04u%02u%02u_%02u%02u%02u",
        value.wYear, value.wMonth, value.wDay,
        value.wHour, value.wMinute, value.wSecond);
    return buffer;
}

std::pair<std::filesystem::path, std::filesystem::path> MakeUniquePaths(
    const std::filesystem::path& directory, const std::wstring& customName) {
    const std::wstring stem = SessionRecorder::SanitizeSessionName(customName) + L"_" + SessionStem();
    for (unsigned suffix = 0; suffix < 10000; ++suffix) {
        std::wstring candidate = stem;
        if (suffix != 0) {
            wchar_t number[16]{};
            swprintf_s(number, L"_%03u", suffix);
            candidate += number;
        }
        auto csv = directory / (candidate + L".csv");
        auto mp4 = directory / (candidate + L".mp4");
        if (!std::filesystem::exists(csv) && !std::filesystem::exists(mp4))
            return {csv, mp4};
    }
    throw std::runtime_error("Cannot allocate a unique session file name");
}

std::string CsvQuote(const std::string& value) {
    std::string result;
    result.reserve(value.size() + 2);
    result.push_back('"');
    for (char c : value) {
        if (c == '"') result.push_back('"');
        result.push_back(c);
    }
    result.push_back('"');
    return result;
}

void WriteJsonCoordinate(std::ostringstream& output, float value) {
    if (std::isfinite(value)) output << value;
    else output << "null";
}

void DrawSkeletonOverlay(std::vector<uint8_t>& bgra, int width, int height,
    const std::vector<BodyResult>& bodies) {
    if (bgra.empty() || width <= 0 || height <= 0) return;

    BITMAPINFO info{};
    info.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    info.bmiHeader.biWidth = width;
    info.bmiHeader.biHeight = -height;
    info.bmiHeader.biPlanes = 1;
    info.bmiHeader.biBitCount = 32;
    info.bmiHeader.biCompression = BI_RGB;
    void* pixels = nullptr;
    HDC dc = CreateCompatibleDC(nullptr);
    HBITMAP bitmap = CreateDIBSection(dc, &info, DIB_RGB_COLORS, &pixels, nullptr, 0);
    if (!dc || !bitmap || !pixels) {
        if (bitmap) DeleteObject(bitmap);
        if (dc) DeleteDC(dc);
        throw std::runtime_error("Cannot create skeleton overlay bitmap");
    }

    HGDIOBJ oldBitmap = SelectObject(dc, bitmap);
    std::memcpy(pixels, bgra.data(), bgra.size());
    SetBkMode(dc, TRANSPARENT);

    for (const auto& body : bodies) {
        const COLORREF color = BodyColors[body.id % BodyColors.size()];
        HPEN pen = CreatePen(PS_SOLID, 4, color);
        HBRUSH brush = CreateSolidBrush(color);
        HGDIOBJ oldPen = SelectObject(dc, pen);
        HGDIOBJ oldBrush = SelectObject(dc, brush);
        auto point = [](const JointResult& joint) {
            return POINT{static_cast<LONG>(joint.rgbPixel.xy.x),
                         static_cast<LONG>(joint.rgbPixel.xy.y)};
        };
        for (const auto& bone : Bones) {
            const auto& a = body.joints[bone.first];
            const auto& b = body.joints[bone.second];
            if (!a.rgbPixelValid || !b.rgbPixelValid ||
                a.confidence < K4ABT_JOINT_CONFIDENCE_LOW ||
                b.confidence < K4ABT_JOINT_CONFIDENCE_LOW) continue;
            const POINT p1 = point(a), p2 = point(b);
            MoveToEx(dc, p1.x, p1.y, nullptr);
            LineTo(dc, p2.x, p2.y);
        }
        for (const auto& joint : body.joints) {
            if (!joint.rgbPixelValid || joint.confidence < K4ABT_JOINT_CONFIDENCE_LOW) continue;
            const POINT p = point(joint);
            Ellipse(dc, p.x - 5, p.y - 5, p.x + 6, p.y + 6);
        }
        const auto& head = body.joints[K4ABT_JOINT_HEAD];
        if (head.rgbPixelValid) {
            const POINT p = point(head);
            const std::wstring label = L"Body ID: " + std::to_wstring(body.id);
            SetTextColor(dc, color);
            TextOutW(dc, p.x + 10, p.y - 28, label.c_str(), static_cast<int>(label.size()));
        }
        SelectObject(dc, oldBrush);
        SelectObject(dc, oldPen);
        DeleteObject(brush);
        DeleteObject(pen);
    }

    std::memcpy(bgra.data(), pixels, bgra.size());
    SelectObject(dc, oldBitmap);
    DeleteObject(bitmap);
    DeleteDC(dc);
}
}

class SessionRecorder::Impl {
public:
    struct VideoFrame {
        uint64_t timestampUs = 0;
        int width = 0;
        int height = 0;
        std::vector<uint8_t> bgra;
        std::vector<BodyResult> bodies;
    };

    ~Impl() { Stop(); }

    void Start(const std::filesystem::path& outputDirectory, const RecordingProfile& requested,
        const std::wstring& customName) {
        RecorderState expected = RecorderState::Idle;
        if (!state.compare_exchange_strong(expected, RecorderState::Starting))
            throw std::logic_error("Recorder is not idle");
        lastError.clear();
        profile = requested;
        csvFrames = videoFrames = droppedFrames = 0;
        firstDeviceTimestampUs = nextVideoTimestampUs = 0;
        hasFirstVideoTimestamp = false;
        startSteady = std::chrono::steady_clock::now();
        mfStarted = false;

        try {
            if (!profile.width || !profile.height || !profile.framesPerSecond || !profile.bitrate)
                throw std::invalid_argument("Invalid recording profile");
            std::filesystem::create_directories(outputDirectory);
            if (!std::filesystem::is_directory(outputDirectory))
                throw std::runtime_error("Output path is not a directory");
            std::tie(csvPath, videoPath) = MakeUniquePaths(outputDirectory, customName);
            csv.open(csvPath, std::ios::binary | std::ios::out);
            if (!csv) throw std::runtime_error("Cannot create CSV output file");
            csv << "device_timestamp_us,unix_timestamp_ms,bodies_json\r\n";
            if (!csv) throw std::runtime_error("Cannot write CSV header");

            CheckHr(MFStartup(MF_VERSION), "MFStartup");
            mfStarted = true;
            ConfigureWriter();
            accepting = true;
            worker = std::thread([this] { WorkerLoop(); });
            state = RecorderState::Recording;
        } catch (...) {
            CleanupAfterFailedStart();
            state = RecorderState::Idle;
            throw;
        }
    }

    void RecordFrame(const RgbBodyFrame& frame) {
        if (state != RecorderState::Recording) return;
        ThrowWorkerFailure();
        if (frame.width != static_cast<int>(profile.width) ||
            frame.height != static_cast<int>(profile.height) ||
            frame.bgra.size() != static_cast<size_t>(frame.width) * frame.height * 4)
            throw std::runtime_error("Captured RGB frame does not match the recording profile");

        const std::string json = SessionRecorder::SerializeBodiesJson(frame.bodies);
        csv << frame.deviceTimestampUs << ',' << frame.unixTimestampMs << ','
            << CsvQuote(json) << "\r\n";
        if (!csv) throw std::runtime_error("CSV write failed (disk full or path unavailable)");
        ++csvFrames;

        const uint64_t intervalUs = 1'000'000ull / profile.framesPerSecond;
        bool due = false;
        if (!hasFirstVideoTimestamp) {
            hasFirstVideoTimestamp = true;
            firstDeviceTimestampUs = frame.deviceTimestampUs;
            nextVideoTimestampUs = frame.deviceTimestampUs + intervalUs;
            due = true;
        } else if (frame.deviceTimestampUs >= nextVideoTimestampUs) {
            due = true;
            do nextVideoTimestampUs += intervalUs;
            while (nextVideoTimestampUs <= frame.deviceTimestampUs);
        }
        if (!due) return;

        VideoFrame video;
        video.timestampUs = frame.deviceTimestampUs;
        video.width = frame.width;
        video.height = frame.height;
        video.bgra = frame.bgra;
        video.bodies = frame.bodies;
        {
            std::lock_guard<std::mutex> lock(queueMutex);
            if (!accepting || queue.size() >= MaxVideoQueueSize) {
                ++droppedFrames;
                return;
            }
            queue.push(std::move(video));
        }
        queueReady.notify_one();
    }

    void Stop() noexcept {
        const RecorderState current = state.load();
        if (current == RecorderState::Idle) return;
        state = RecorderState::Stopping;
        {
            std::lock_guard<std::mutex> lock(queueMutex);
            accepting = false;
        }
        queueReady.notify_all();
        if (worker.joinable()) worker.join();

        if (writer) {
            const HRESULT hr = writer->Finalize();
            if (FAILED(hr)) SetError("MP4 finalization failed", hr);
            writer.Reset();
        }
        if (csv.is_open()) {
            csv.flush();
            if (!csv && lastError.empty()) lastError = "CSV finalization failed";
            csv.close();
        }
        if (mfStarted) {
            MFShutdown();
            mfStarted = false;
        }
        state = RecorderState::Idle;
    }

    RecordingStats Stats() const {
        RecordingStats result;
        result.state = state.load();
        result.csvFrames = csvFrames.load();
        result.videoFrames = videoFrames.load();
        result.droppedVideoFrames = droppedFrames.load();
        result.csvPath = csvPath;
        result.videoPath = videoPath;
        if (result.state != RecorderState::Idle) {
            result.elapsedMs = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - startSteady).count());
        }
        std::lock_guard<std::mutex> lock(errorMutex);
        result.lastError = lastError;
        return result;
    }

    void ConfigureWriter() {
        ComPtr<IMFAttributes> attributes;
        CheckHr(MFCreateAttributes(&attributes, 3), "MFCreateAttributes");
        CheckHr(attributes->SetUINT32(MF_READWRITE_ENABLE_HARDWARE_TRANSFORMS, TRUE),
            "Enable Media Foundation hardware transforms");
        CheckHr(attributes->SetUINT32(MF_SINK_WRITER_DISABLE_THROTTLING, TRUE),
            "Disable Media Foundation throttling");
        CheckHr(MFCreateSinkWriterFromURL(videoPath.c_str(), nullptr, attributes.Get(), &writer),
            "Create MP4 sink writer");

        ComPtr<IMFMediaType> outputType;
        CheckHr(MFCreateMediaType(&outputType), "Create H.264 output type");
        CheckHr(outputType->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video), "Set output major type");
        CheckHr(outputType->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_H264), "Set H.264 output type");
        CheckHr(outputType->SetUINT32(MF_MT_AVG_BITRATE, profile.bitrate), "Set video bitrate");
        CheckHr(outputType->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive),
            "Set progressive video");
        CheckHr(MFSetAttributeSize(outputType.Get(), MF_MT_FRAME_SIZE, profile.width, profile.height),
            "Set video dimensions");
        CheckHr(MFSetAttributeRatio(outputType.Get(), MF_MT_FRAME_RATE,
            profile.framesPerSecond, 1), "Set output frame rate");
        CheckHr(MFSetAttributeRatio(outputType.Get(), MF_MT_PIXEL_ASPECT_RATIO, 1, 1),
            "Set pixel aspect ratio");
        CheckHr(writer->AddStream(outputType.Get(), &streamIndex), "Add MP4 video stream");

        ComPtr<IMFMediaType> inputType;
        CheckHr(MFCreateMediaType(&inputType), "Create RGB input type");
        CheckHr(inputType->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video), "Set input major type");
        CheckHr(inputType->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_RGB32), "Set RGB32 input type");
        CheckHr(inputType->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive),
            "Set input progressive video");
        CheckHr(MFSetAttributeSize(inputType.Get(), MF_MT_FRAME_SIZE, profile.width, profile.height),
            "Set input dimensions");
        CheckHr(MFSetAttributeRatio(inputType.Get(), MF_MT_FRAME_RATE,
            profile.framesPerSecond, 1), "Set input frame rate");
        CheckHr(MFSetAttributeRatio(inputType.Get(), MF_MT_PIXEL_ASPECT_RATIO, 1, 1),
            "Set input pixel aspect ratio");
        CheckHr(writer->SetInputMediaType(streamIndex, inputType.Get(), nullptr),
            "Configure RGB input conversion");
        CheckHr(writer->BeginWriting(), "Begin MP4 writing");
    }

    void WorkerLoop() noexcept {
        const HRESULT com = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        const bool uninitialize = SUCCEEDED(com);
        try {
            while (true) {
                VideoFrame frame;
                {
                    std::unique_lock<std::mutex> lock(queueMutex);
                    queueReady.wait(lock, [this] { return !queue.empty() || !accepting; });
                    if (queue.empty()) break;
                    frame = std::move(queue.front());
                    queue.pop();
                }
                DrawSkeletonOverlay(frame.bgra, frame.width, frame.height, frame.bodies);
                WriteVideoFrame(frame);
                ++videoFrames;
            }
        } catch (const std::exception& error) {
            {
                std::lock_guard<std::mutex> lock(errorMutex);
                lastError = error.what();
            }
            std::lock_guard<std::mutex> lock(queueMutex);
            accepting = false;
            while (!queue.empty()) queue.pop();
        }
        if (uninitialize) CoUninitialize();
    }

    void WriteVideoFrame(const VideoFrame& frame) {
        const DWORD byteCount = profile.width * profile.height * 4;
        ComPtr<IMFMediaBuffer> buffer;
        CheckHr(MFCreateMemoryBuffer(byteCount, &buffer), "Create video sample buffer");
        BYTE* destination = nullptr;
        CheckHr(buffer->Lock(&destination, nullptr, nullptr), "Lock video sample buffer");
        const size_t stride = static_cast<size_t>(profile.width) * 4;
        for (uint32_t row = 0; row < profile.height; ++row) {
            std::memcpy(destination + static_cast<size_t>(row) * stride,
                frame.bgra.data() + static_cast<size_t>(profile.height - 1 - row) * stride, stride);
        }
        buffer->Unlock();
        CheckHr(buffer->SetCurrentLength(byteCount), "Set video sample size");

        ComPtr<IMFSample> sample;
        CheckHr(MFCreateSample(&sample), "Create video sample");
        CheckHr(sample->AddBuffer(buffer.Get()), "Attach video sample buffer");
        const LONGLONG sampleTime = static_cast<LONGLONG>(frame.timestampUs - firstDeviceTimestampUs) * 10;
        const LONGLONG duration = 10'000'000ll / profile.framesPerSecond;
        CheckHr(sample->SetSampleTime(sampleTime), "Set video sample time");
        CheckHr(sample->SetSampleDuration(duration), "Set video sample duration");
        CheckHr(writer->WriteSample(streamIndex, sample.Get()), "Encode video sample");
    }

    void ThrowWorkerFailure() const {
        std::lock_guard<std::mutex> lock(errorMutex);
        if (!lastError.empty()) throw std::runtime_error(lastError);
    }

    void SetError(const char* text, HRESULT hr) noexcept {
        std::ostringstream message;
        message << text << " (HRESULT 0x" << std::hex << static_cast<unsigned long>(hr) << ')';
        std::lock_guard<std::mutex> lock(errorMutex);
        if (lastError.empty()) lastError = message.str();
    }

    void CleanupAfterFailedStart() noexcept {
        accepting = false;
        writer.Reset();
        if (csv.is_open()) csv.close();
        if (mfStarted) {
            MFShutdown();
            mfStarted = false;
        }
        std::error_code ignored;
        if (!csvPath.empty()) std::filesystem::remove(csvPath, ignored);
        if (!videoPath.empty()) std::filesystem::remove(videoPath, ignored);
    }

    RecordingProfile profile{};
    std::atomic<RecorderState> state{RecorderState::Idle};
    std::atomic<uint64_t> csvFrames{0}, videoFrames{0}, droppedFrames{0};
    std::chrono::steady_clock::time_point startSteady{};
    std::filesystem::path csvPath, videoPath;
    std::ofstream csv;
    bool mfStarted = false;
    ComPtr<IMFSinkWriter> writer;
    DWORD streamIndex = 0;
    uint64_t firstDeviceTimestampUs = 0;
    uint64_t nextVideoTimestampUs = 0;
    bool hasFirstVideoTimestamp = false;

    mutable std::mutex errorMutex;
    std::string lastError;
    std::mutex queueMutex;
    std::condition_variable queueReady;
    std::queue<VideoFrame> queue;
    bool accepting = false;
    std::thread worker;
};

SessionRecorder::SessionRecorder() : impl_(std::make_unique<Impl>()) {}
SessionRecorder::~SessionRecorder() = default;

void SessionRecorder::Start(const std::filesystem::path& outputDirectory,
    const RecordingProfile& profile, const std::wstring& customName) {
    impl_->Start(outputDirectory, profile, customName);
}

void SessionRecorder::RecordFrame(const RgbBodyFrame& frame) { impl_->RecordFrame(frame); }
void SessionRecorder::Stop() noexcept { impl_->Stop(); }
RecordingStats SessionRecorder::GetStats() const { return impl_->Stats(); }
RecorderState SessionRecorder::GetState() const { return impl_->state.load(); }

std::string SessionRecorder::SerializeBodiesJson(const std::vector<BodyResult>& bodies) {
    std::ostringstream json;
    json.imbue(std::locale::classic());
    json << std::fixed << std::setprecision(3) << '[';
    for (size_t bodyIndex = 0; bodyIndex < bodies.size(); ++bodyIndex) {
        if (bodyIndex) json << ',';
        const auto& body = bodies[bodyIndex];
        json << "{\"id\":" << body.id << ",\"joints\":[";
        for (int jointIndex = 0; jointIndex < K4ABT_JOINT_COUNT; ++jointIndex) {
            if (jointIndex) json << ',';
            const auto& joint = body.joints[jointIndex];
            json << "{\"id\":" << jointIndex << ",\"parent_id\":" << joint.parentId
                 << ",\"x_mm\":";
            WriteJsonCoordinate(json, joint.positionMm.xyz.x);
            json << ",\"y_mm\":";
            WriteJsonCoordinate(json, joint.positionMm.xyz.y);
            json << ",\"z_mm\":";
            WriteJsonCoordinate(json, joint.positionMm.xyz.z);
            json << ",\"local_x_mm\":";
            WriteJsonCoordinate(json, joint.localPositionMm.xyz.x);
            json << ",\"local_y_mm\":";
            WriteJsonCoordinate(json, joint.localPositionMm.xyz.y);
            json << ",\"local_z_mm\":";
            WriteJsonCoordinate(json, joint.localPositionMm.xyz.z);
            json << ",\"orientation_w\":";
            WriteJsonCoordinate(json, joint.orientation.wxyz.w);
            json << ",\"orientation_x\":";
            WriteJsonCoordinate(json, joint.orientation.wxyz.x);
            json << ",\"orientation_y\":";
            WriteJsonCoordinate(json, joint.orientation.wxyz.y);
            json << ",\"orientation_z\":";
            WriteJsonCoordinate(json, joint.orientation.wxyz.z);
            json << ",\"local_orientation_w\":";
            WriteJsonCoordinate(json, joint.localOrientation.wxyz.w);
            json << ",\"local_orientation_x\":";
            WriteJsonCoordinate(json, joint.localOrientation.wxyz.x);
            json << ",\"local_orientation_y\":";
            WriteJsonCoordinate(json, joint.localOrientation.wxyz.y);
            json << ",\"local_orientation_z\":";
            WriteJsonCoordinate(json, joint.localOrientation.wxyz.z);
            json << ",\"confidence\":" << static_cast<int>(joint.confidence) << '}';
        }
        json << "]}";
    }
    json << ']';
    return json.str();
}

std::wstring SessionRecorder::SanitizeSessionName(const std::wstring& customName) {
    size_t begin = 0, end = customName.size();
    while (begin < end && std::iswspace(customName[begin])) ++begin;
    while (end > begin && (std::iswspace(customName[end - 1]) || customName[end - 1] == L'.')) --end;
    std::wstring result;
    result.reserve(std::min<size_t>(end - begin, 64));
    constexpr wchar_t invalid[] = L"<>:\"/\\|?*";
    for (size_t index = begin; index < end && result.size() < 64; ++index) {
        const wchar_t value = customName[index];
        result.push_back(value < 32 || std::wcschr(invalid, value) ? L'_' : value);
    }
    while (!result.empty() && (result.back() == L' ' || result.back() == L'.')) result.pop_back();
    if (!result.empty() && result.back() >= 0xD800 && result.back() <= 0xDBFF) result.pop_back();
    if (result.empty()) result = L"session";

    std::wstring upper = result;
    std::transform(upper.begin(), upper.end(), upper.begin(), std::towupper);
    const std::wstring base = upper.substr(0, upper.find(L'.'));
    const bool reserved = base == L"CON" || base == L"PRN" || base == L"AUX" || base == L"NUL" ||
        (base.size() == 4 && (base.rfind(L"COM", 0) == 0 || base.rfind(L"LPT", 0) == 0) &&
         base[3] >= L'1' && base[3] <= L'9');
    if (reserved) result.insert(result.begin(), L'_');
    return result;
}
