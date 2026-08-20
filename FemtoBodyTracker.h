#pragma once

#include <cstdint>
#include <mutex>
#include <unordered_map>
#include <vector>
#include <k4a/k4a.h>
#include <k4abt.h>

class BodyReIdentifier;

struct JointResult {
    k4a_float3_t positionMm{};
    k4a_float3_t localPositionMm{};
    k4a_quaternion_t orientation{};
    k4a_quaternion_t localOrientation{};
    int32_t parentId = -1;
    k4abt_joint_confidence_level_t confidence = K4ABT_JOINT_CONFIDENCE_NONE;
    k4a_float2_t rgbPixel{};
    bool rgbPixelValid = false;
};

struct BodyResult {
    uint32_t id = 0;
    JointResult joints[K4ABT_JOINT_COUNT]{};
};

// Computes parent-relative positions and orientations from SDK global poses.
// The PELVIS local values remain all-zero and its parentId is -1.
void PopulateJointLocalTransforms(BodyResult& body);

struct RgbBodyFrame {
    uint64_t deviceTimestampUs = 0;
    int64_t unixTimestampMs = 0;
    int width = 0;
    int height = 0;
    int strideBytes = 0;
    std::vector<uint8_t> bgra;
    std::vector<BodyResult> bodies;
};

class FemtoBodyTracker {
public:
    FemtoBodyTracker() = default;
    ~FemtoBodyTracker();
    FemtoBodyTracker(const FemtoBodyTracker&) = delete;
    FemtoBodyTracker& operator=(const FemtoBodyTracker&) = delete;

    void Start(uint32_t deviceIndex = 0);
    void Stop();
    bool Update(RgbBodyFrame& output, int32_t timeoutMs = 1000);

    std::vector<uint32_t> GetBodyIds() const;
    bool GetJointPosition(uint32_t bodyId, k4abt_joint_id_t jointId,
        k4a_float3_t& positionMm,
        k4abt_joint_confidence_level_t* confidence = nullptr) const;

private:
    k4a_device_t device_ = nullptr;
    k4abt_tracker_t tracker_ = nullptr;
    k4a_calibration_t calibration_{};
    void* wicFactory_ = nullptr;
    bool comInitialized_ = false;
    mutable std::mutex mutex_;
    std::unordered_map<uint32_t, BodyResult> latestBodies_;
    BodyReIdentifier* reIdentifier_ = nullptr;
};
