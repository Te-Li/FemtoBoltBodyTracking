#pragma once

#include "FemtoBodyTracker.h"

#include <cstdint>
#include <unordered_map>
#include <vector>

// Maps transient SDK tracking IDs to stable application-level IDs.
class BodyReIdentifier {
public:
    struct Config {
        uint64_t retentionUs = 2'000'000;
        float maximumMatchDistanceMm = 750.0f;
    };

    BodyReIdentifier();
    explicit BodyReIdentifier(Config config);
    void Reset();
    void Apply(uint64_t timestampUs, std::vector<BodyResult>& bodies);

private:
    struct Track {
        uint32_t sdkId = 0;
        uint64_t lastSeenUs = 0;
        k4a_float3_t anchorMm{};
        bool anchorValid = false;
    };

    static bool FindAnchor(const BodyResult& body, k4a_float3_t& anchor);
    uint32_t AllocateStableId();

    Config config_;
    uint32_t nextStableId_ = 1;
    std::unordered_map<uint32_t, Track> tracks_;
};
