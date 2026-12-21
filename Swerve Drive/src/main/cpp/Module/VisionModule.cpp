
#include "Modules/VisionModule.h"

#include <core/LimelightHelpers.h>
#include <CTRE/phoenix6/Pigeon2.hpp>


#include <cmath>

VisionModule::VisionModule() {}

void VisionModule::Update(
    double gyroYaw,
    double gyroRate
) {
    // Send robot gyro orientation to Limelight
    LimelightHelpers::SetRobotOrientation(
        "limelightmain",
        ,
        0, 0, 0, 0, 0
    );

    // Get MegaTag2 pose estimate
    auto mt2 =
        LimelightHelpers::getBotPoseEstimate_wpiBlue_MegaTag2(
            "limelightmain"
        );

    // Check if AprilTags are detected
    if (mt2.tagCount == 0) {
        return;
    }

    // Reject vision while spinning too fast
    if (std::abs(gyroRate) > 720.0) {
        return;
    }

    // Save the vision pose
    m_visionPose = mt2.pose;
}

frc::Pose2d VisionModule::GetVisionPose() {
    return m_visionPose;
}
