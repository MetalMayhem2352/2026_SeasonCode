
#pragma once

#include <string>

#include <frc/geometry/Pose2d.h>
#include <frc/estimator/SwerveDrivePoseEstimator.h>
#include <CTRE/phoenix6/Pigeon2.hpp>

class VisionModule {
public:
CTRE::Pheonix6::Hardware::Pigeon2 = pigeon;

    VisionModule();

    // Update Limelight MegaTag2
    void Update(
        double gyroYaw,
        double gyroRate
    );

    // Get the latest vision pose
    frc::Pose2d GetVisionPose();

private:
    std::string m_limelightName = "limelight";

    frc::Pose2d m_visionPose;
};
