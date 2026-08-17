#include "FemtoBodyTracker.h"
#include "JointDefinitions.h"
#include "RgbPreview.h"

#include <iostream>
#include <stdexcept>
#include <utility>

int main() {
    try {
        FemtoBodyTracker tracker;
        tracker.Start();

        // The preview is debug UI only. Remove these two lines in a headless application.
        RgbPreview preview;
        preview.Create();

        while (preview.ProcessMessages()) {
            RgbBodyFrame frame;
            if (!tracker.Update(frame, 100)) continue;

            // Example: query the right wrist for every currently tracked body.
            for (uint32_t bodyId : tracker.GetBodyIds()) {
                k4a_float3_t p{};
                k4abt_joint_confidence_level_t confidence{};
                if (tracker.GetJointPosition(bodyId, K4ABT_JOINT_WRIST_RIGHT, p, &confidence)) {
                    std::cout << "\rBody " << bodyId << " | joint "
                              << int(K4ABT_JOINT_WRIST_RIGHT) << " "
                              << JointNames[K4ABT_JOINT_WRIST_RIGHT]
                              << " | X=" << p.xyz.x << " Y=" << p.xyz.y << " Z=" << p.xyz.z
                              << " mm | confidence=" << int(confidence) << "       ";
                }
            }
            preview.Show(std::move(frame));
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Fatal: " << e.what() << '\n';
        return 1;
    }
}
