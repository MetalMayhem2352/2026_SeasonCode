#include "Pathing/CTRESwerveDrive.h"
#include "Pathing/TunerConstants.h"
#include <frc/RobotBase.h>

namespace Pathing
{
    CTRESwerveDrive::CTRESwerveDrive()
    {
        if (frc::RobotBase::IsSimulation()) 
        {
            for (int i = 0; i < 4; ++i) 
            {
                swerveDrive.GetModule(i).GetSteerMotor().GetSimState().SetMotorType(
                    ctre::phoenix6::sim::TalonFXSimState::MotorType::KrakenX44);
            }
        }

        odometry = new Odometry(&swerveDrive, new ctre::phoenix6::hardware::Pigeon2(Constants::pigeonID, Constants::CANIVOUR_NAME));
    }
    
    CTRESwerveDrive::~CTRESwerveDrive()
    {
        
    }
    
    void CTRESwerveDrive::Update()
    {
        odometry->Update();
    }
    
    void CTRESwerveDrive::Move(double x, double z, double rotation)
    {
        swerveDrive.SetControl(m_driveRequest.WithVelocityX(z * 0.8 * TunerConstants::kSpeedAt12Volts).WithVelocityY(x * 0.8 * TunerConstants::kSpeedAt12Volts).WithRotationalRate(rotation * 0.30 * TunerConstants::kRotationSpeedAt12Volts));
    }
    
    void CTRESwerveDrive::ResetYaw()
    {
        swerveDrive.SeedFieldCentric(frc::Rotation2d(180_deg));
    }
    
    double CTRESwerveDrive::GetYaw()
    {
        return swerveDrive.GetPigeon2().GetYaw().GetValue().value();
    }

    Odometry* CTRESwerveDrive::GetOdometery()
    {
        return odometry;
    }

    TunerSwerveDrivetrain& CTRESwerveDrive::GetDrivetrain() 
    { 
        return swerveDrive; 
    }
}