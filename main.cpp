#include "FemtoBodyTracker.h"
#include "RgbPreview.h"
#include "SessionRecorder.h"

#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace {
std::wstring Widen(const std::string& text) {
    if (text.empty()) return {};
    const int length = MultiByteToWideChar(CP_UTF8, 0, text.data(),
        static_cast<int>(text.size()), nullptr, 0);
    if (length <= 0) return std::wstring(text.begin(), text.end());
    std::wstring result(static_cast<size_t>(length), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, text.data(), static_cast<int>(text.size()),
        result.data(), length);
    return result;
}

std::wstring RecordingStatus(const RecordingStats& stats) {
    std::wostringstream status;
    const uint64_t totalSeconds = stats.elapsedMs / 1000;
    status << L"录制中  " << std::setfill(L'0') << std::setw(2) << totalSeconds / 3600
           << L':' << std::setw(2) << (totalSeconds / 60) % 60
           << L':' << std::setw(2) << totalSeconds % 60 << std::setfill(L' ')
           << L"  CSV帧: " << stats.csvFrames
           << L"  视频帧: " << stats.videoFrames
           << L"  视频丢帧: " << stats.droppedVideoFrames;
    return status.str();
}
}

int main() {
    try {
        FemtoBodyTracker tracker;
        tracker.Start();
        RgbPreview preview;
        preview.Create();
        SessionRecorder recorder;

        while (preview.ProcessMessages()) {
            PreviewCommand command{};
            if (preview.ConsumeCommand(command)) {
                if (command == PreviewCommand::StartRecording &&
                    recorder.GetState() == RecorderState::Idle) {
                    preview.SetStatus(L"正在创建 CSV 和 MP4…");
                    try {
                        recorder.Start(preview.GetOutputDirectory());
                        preview.SetRecording(true);
                        preview.SetStatus(RecordingStatus(recorder.GetStats()));
                    } catch (const std::exception& error) {
                        recorder.Stop();
                        preview.SetRecording(false);
                        preview.SetStatus(L"录制启动失败");
                        preview.ShowError(Widen(error.what()));
                    }
                } else if (command == PreviewCommand::StopRecording &&
                    recorder.GetState() != RecorderState::Idle) {
                    preview.SetStatus(L"正在结束录制并封装 MP4…");
                    recorder.Stop();
                    const auto finished = recorder.GetStats();
                    if (finished.lastError.empty()) {
                        preview.SetStatus(L"录制完成：" + finished.videoPath.filename().wstring());
                    } else {
                        preview.SetStatus(L"录制结束，但写入发生错误");
                        preview.ShowError(Widen(finished.lastError));
                    }
                    preview.SetRecording(false);
                }
            }

            RgbBodyFrame frame;
            if (!tracker.Update(frame, 100)) continue;
            if (recorder.GetState() == RecorderState::Recording) {
                try {
                    recorder.RecordFrame(frame);
                    const auto stats = recorder.GetStats();
                    if (!stats.lastError.empty()) throw std::runtime_error(stats.lastError);
                    preview.SetStatus(RecordingStatus(stats));
                } catch (const std::exception& error) {
                    recorder.Stop();
                    preview.SetStatus(L"录制因写入错误而停止");
                    preview.ShowError(Widen(error.what()));
                    preview.SetRecording(false);
                }
            }
            preview.Show(std::move(frame));
        }
        recorder.Stop();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Fatal: " << error.what() << '\n';
        MessageBoxA(nullptr, error.what(), "Femto Bolt fatal error", MB_OK | MB_ICONERROR);
        return 1;
    }
}
