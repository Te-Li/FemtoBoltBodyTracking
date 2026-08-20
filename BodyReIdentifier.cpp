#include "BodyReIdentifier.h"

#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace {
float Distance(const k4a_float3_t& a, const k4a_float3_t& b) {
    const float dx = a.xyz.x - b.xyz.x;
    const float dy = a.xyz.y - b.xyz.y;
    const float dz = a.xyz.z - b.xyz.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}
}

BodyReIdentifier::BodyReIdentifier() : BodyReIdentifier(Config{}) {}
BodyReIdentifier::BodyReIdentifier(Config config) : config_(config) {}

void BodyReIdentifier::Reset() {
    tracks_.clear();
    nextStableId_ = 1;
}

bool BodyReIdentifier::FindAnchor(const BodyResult& body, k4a_float3_t& anchor) {
    constexpr k4abt_joint_id_t candidates[] = {
        K4ABT_JOINT_PELVIS, K4ABT_JOINT_SPINE_NAVEL, K4ABT_JOINT_SPINE_CHEST
    };
    for (const auto jointId : candidates) {
        const auto& joint = body.joints[jointId];
        if (joint.confidence != K4ABT_JOINT_CONFIDENCE_NONE &&
            std::isfinite(joint.positionMm.xyz.x) && std::isfinite(joint.positionMm.xyz.y) &&
            std::isfinite(joint.positionMm.xyz.z)) {
            anchor = joint.positionMm;
            return true;
        }
    }
    return false;
}

uint32_t BodyReIdentifier::AllocateStableId() {
    while (!nextStableId_ || tracks_.find(nextStableId_) != tracks_.end()) ++nextStableId_;
    return nextStableId_++;
}

void BodyReIdentifier::Apply(uint64_t timestampUs, std::vector<BodyResult>& bodies) {
    for (auto it = tracks_.begin(); it != tracks_.end();) {
        const uint64_t age = timestampUs >= it->second.lastSeenUs ? timestampUs - it->second.lastSeenUs : 0;
        if (age > config_.retentionUs) it = tracks_.erase(it);
        else ++it;
    }

    struct Detection {
        size_t index = 0;
        uint32_t sdkId = 0;
        k4a_float3_t anchor{};
        bool anchorValid = false;
        uint32_t stableId = 0;
    };
    std::vector<Detection> detections;
    detections.reserve(bodies.size());
    std::unordered_set<uint32_t> assignedTracks;

    for (size_t index = 0; index < bodies.size(); ++index) {
        Detection detection{};
        detection.index = index;
        detection.sdkId = bodies[index].id;
        detection.anchorValid = FindAnchor(bodies[index], detection.anchor);
        for (const auto& item : tracks_) {
            if (item.second.sdkId == detection.sdkId && !assignedTracks.count(item.first)) {
                detection.stableId = item.first;
                assignedTracks.insert(item.first);
                break;
            }
        }
        detections.push_back(detection);
    }

    struct Candidate { float distance; size_t detection; uint32_t track; };
    std::vector<Candidate> candidates;
    for (size_t detectionIndex = 0; detectionIndex < detections.size(); ++detectionIndex) {
        const auto& detection = detections[detectionIndex];
        if (detection.stableId || !detection.anchorValid) continue;
        for (const auto& item : tracks_) {
            if (assignedTracks.count(item.first) || !item.second.anchorValid) continue;
            const float distance = Distance(detection.anchor, item.second.anchorMm);
            if (distance <= config_.maximumMatchDistanceMm)
                candidates.push_back({distance, detectionIndex, item.first});
        }
    }
    std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
        return a.distance < b.distance;
    });
    for (const auto& candidate : candidates) {
        auto& detection = detections[candidate.detection];
        if (detection.stableId || assignedTracks.count(candidate.track)) continue;
        detection.stableId = candidate.track;
        assignedTracks.insert(candidate.track);
    }

    for (auto& detection : detections) {
        if (!detection.stableId) detection.stableId = AllocateStableId();
        Track& track = tracks_[detection.stableId];
        track.sdkId = detection.sdkId;
        track.lastSeenUs = timestampUs;
        if (detection.anchorValid) {
            track.anchorMm = detection.anchor;
            track.anchorValid = true;
        }
        bodies[detection.index].id = detection.stableId;
    }
}
