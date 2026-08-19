#include "FemtoBodyTracker.h"

#include <windows.h>
#include <wincodec.h>
#include <chrono>
#include <stdexcept>
#include <utility>

namespace {
void Check(k4a_result_t result, const char* message) {
    if (result != K4A_RESULT_SUCCEEDED) throw std::runtime_error(message);
}

void CheckHr(HRESULT result, const char* message) {
    if (FAILED(result)) throw std::runtime_error(message);
}

void DecodeMjpg(IWICImagingFactory* factory, k4a_image_t image, RgbBodyFrame& output) {
    IWICStream* stream = nullptr;
    IWICBitmapDecoder* decoder = nullptr;
    IWICBitmapFrameDecode* frame = nullptr;
    IWICFormatConverter* converter = nullptr;
    try {
        CheckHr(factory->CreateStream(&stream), "Cannot create WIC stream");
        CheckHr(stream->InitializeFromMemory(k4a_image_get_buffer(image),
            static_cast<DWORD>(k4a_image_get_size(image))), "Cannot read MJPEG frame");
        CheckHr(factory->CreateDecoderFromStream(stream, nullptr, WICDecodeMetadataCacheOnDemand, &decoder),
            "Cannot decode MJPEG frame");
        CheckHr(decoder->GetFrame(0, &frame), "Cannot get MJPEG bitmap");
        CheckHr(factory->CreateFormatConverter(&converter), "Cannot create BGRA converter");
        CheckHr(converter->Initialize(frame, GUID_WICPixelFormat32bppBGRA,
            WICBitmapDitherTypeNone, nullptr, 0.0, WICBitmapPaletteTypeCustom),
            "Cannot convert MJPEG to BGRA");
        UINT width = 0, height = 0;
        CheckHr(converter->GetSize(&width, &height), "Cannot get RGB size");
        output.width = static_cast<int>(width);
        output.height = static_cast<int>(height);
        output.strideBytes = output.width * 4;
        output.bgra.resize(static_cast<size_t>(output.strideBytes) * output.height);
        CheckHr(converter->CopyPixels(nullptr, output.strideBytes,
            static_cast<UINT>(output.bgra.size()), output.bgra.data()), "Cannot copy RGB pixels");
    } catch (...) {
        if (converter) converter->Release();
        if (frame) frame->Release();
        if (decoder) decoder->Release();
        if (stream) stream->Release();
        throw;
    }
    converter->Release(); frame->Release(); decoder->Release(); stream->Release();
}
}

FemtoBodyTracker::~FemtoBodyTracker() { Stop(); }

void FemtoBodyTracker::Start(uint32_t deviceIndex) {
    if (device_ || tracker_) throw std::logic_error("Tracker already started");
    try {
        Check(k4a_device_open(deviceIndex, &device_), "Cannot open Femto Bolt");
        k4a_device_configuration_t config = K4A_DEVICE_CONFIG_INIT_DISABLE_ALL;
        config.camera_fps = K4A_FRAMES_PER_SECOND_30;
        config.depth_mode = K4A_DEPTH_MODE_NFOV_UNBINNED;
        // Femto Bolt exposes its physical RGB stream as MJPEG through the K4A
        // Wrapper. Decode it with Windows Imaging Component for the debug UI.
        config.color_format = K4A_IMAGE_FORMAT_COLOR_MJPG;
        config.color_resolution = K4A_COLOR_RESOLUTION_720P;
        config.synchronized_images_only = true;
        Check(k4a_device_start_cameras(device_, &config), "Cannot start RGB/depth streams");
        Check(k4a_device_get_calibration(device_, config.depth_mode, config.color_resolution, &calibration_),
            "Cannot get calibration");
        const HRESULT comResult = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        if (SUCCEEDED(comResult)) comInitialized_ = true;
        else if (comResult != RPC_E_CHANGED_MODE) CheckHr(comResult, "Cannot initialize COM");
        IWICImagingFactory* factory = nullptr;
        CheckHr(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER,
            IID_PPV_ARGS(&factory)), "Cannot create WIC imaging factory");
        wicFactory_ = factory;
        k4abt_tracker_configuration_t trackerConfig = K4ABT_TRACKER_CONFIG_DEFAULT;
        trackerConfig.processing_mode = K4ABT_TRACKER_PROCESSING_MODE_GPU_DIRECTML;
        // K4ABT 1.1.2 resolves its default model beside the executable through
        // a narrow-character path. An explicit ASCII-only SDK path avoids
        // failures when this project lives below a directory containing Chinese.
        trackerConfig.model_path = FEMTO_K4ABT_MODEL_PATH;
        Check(k4abt_tracker_create(&calibration_, trackerConfig, &tracker_), "Cannot create body tracker");
    } catch (...) {
        Stop();
        throw;
    }
}

void FemtoBodyTracker::Stop() {
    if (tracker_) {
        k4abt_tracker_shutdown(tracker_);
        k4abt_tracker_destroy(tracker_);
        tracker_ = nullptr;
    }
    if (device_) {
        k4a_device_stop_cameras(device_);
        k4a_device_close(device_);
        device_ = nullptr;
    }
    if (wicFactory_) {
        static_cast<IWICImagingFactory*>(wicFactory_)->Release();
        wicFactory_ = nullptr;
    }
    if (comInitialized_) {
        CoUninitialize();
        comInitialized_ = false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    latestBodies_.clear();
}

bool FemtoBodyTracker::Update(RgbBodyFrame& output, int32_t timeoutMs) {
    if (!device_ || !tracker_) throw std::logic_error("Call Start first");
    k4a_capture_t capture = nullptr;
    const auto getResult = k4a_device_get_capture(device_, &capture, timeoutMs);
    if (getResult == K4A_WAIT_RESULT_TIMEOUT) return false;
    if (getResult != K4A_WAIT_RESULT_SUCCEEDED) throw std::runtime_error("Capture failed");
    const auto unixTimestampMs = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    uint64_t deviceTimestampUs = 0;
    if (k4a_image_t capturedColor = k4a_capture_get_color_image(capture)) {
        deviceTimestampUs = k4a_image_get_device_timestamp_usec(capturedColor);
        k4a_image_release(capturedColor);
    }
    const auto enqueueResult = k4abt_tracker_enqueue_capture(tracker_, capture, K4A_WAIT_INFINITE);
    k4a_capture_release(capture);
    if (enqueueResult != K4A_WAIT_RESULT_SUCCEEDED) throw std::runtime_error("Tracker enqueue failed");

    k4abt_frame_t trackedFrame = nullptr;
    if (k4abt_tracker_pop_result(tracker_, &trackedFrame, K4A_WAIT_INFINITE) != K4A_WAIT_RESULT_SUCCEEDED)
        throw std::runtime_error("Tracker result failed");

    output = {};
    output.deviceTimestampUs = deviceTimestampUs;
    output.unixTimestampMs = unixTimestampMs;
    k4a_capture_t trackedCapture = k4abt_frame_get_capture(trackedFrame);
    k4a_image_t color = k4a_capture_get_color_image(trackedCapture);
    if (!color) {
        k4a_capture_release(trackedCapture);
        k4abt_frame_release(trackedFrame);
        throw std::runtime_error("Synchronized RGB image missing");
    }
    DecodeMjpg(static_cast<IWICImagingFactory*>(wicFactory_), color, output);
    k4a_image_release(color);

    std::unordered_map<uint32_t, BodyResult> latest;
    const uint32_t count = k4abt_frame_get_num_bodies(trackedFrame);
    output.bodies.reserve(count);
    for (uint32_t bodyIndex = 0; bodyIndex < count; ++bodyIndex) {
        BodyResult body{};
        body.id = k4abt_frame_get_body_id(trackedFrame, bodyIndex);
        k4abt_skeleton_t skeleton{};
        Check(k4abt_frame_get_body_skeleton(trackedFrame, bodyIndex, &skeleton), "Skeleton read failed");
        for (int j = 0; j < K4ABT_JOINT_COUNT; ++j) {
            body.joints[j].positionMm = skeleton.joints[j].position;
            body.joints[j].confidence = skeleton.joints[j].confidence_level;
            int valid = 0;
            if (skeleton.joints[j].confidence_level != K4ABT_JOINT_CONFIDENCE_NONE &&
                k4a_calibration_3d_to_2d(&calibration_, &skeleton.joints[j].position,
                    K4A_CALIBRATION_TYPE_DEPTH, K4A_CALIBRATION_TYPE_COLOR,
                    &body.joints[j].rgbPixel, &valid) == K4A_RESULT_SUCCEEDED)
                body.joints[j].rgbPixelValid = valid != 0;
        }
        latest.emplace(body.id, body);
        output.bodies.push_back(body);
    }
    k4a_capture_release(trackedCapture);
    k4abt_frame_release(trackedFrame);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latestBodies_ = std::move(latest);
    }
    return true;
}

std::vector<uint32_t> FemtoBodyTracker::GetBodyIds() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<uint32_t> ids;
    ids.reserve(latestBodies_.size());
    for (const auto& item : latestBodies_) ids.push_back(item.first);
    return ids;
}

bool FemtoBodyTracker::GetJointPosition(uint32_t bodyId, k4abt_joint_id_t jointId,
    k4a_float3_t& positionMm, k4abt_joint_confidence_level_t* confidence) const {
    if (jointId < 0 || jointId >= K4ABT_JOINT_COUNT) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto body = latestBodies_.find(bodyId);
    if (body == latestBodies_.end()) return false;
    const JointResult& joint = body->second.joints[jointId];
    if (joint.confidence == K4ABT_JOINT_CONFIDENCE_NONE) return false;
    positionMm = joint.positionMm;
    if (confidence) *confidence = joint.confidence;
    return true;
}
