/**
 * @file RobotCalibration.h
 * @brief BananaSim calibration for Raven (MetalMayhem2352 2026 season code).
 *
 * Combined setup: your existing modules (intake, shooter, funnel, turret,
 * basket) plus the prebuilt swerve tests, all calling module functions so
 * clamps/interlocks stay in charge. BananaSim never commands raw motors.
 *
 * Wiring (important): m_calibration is constructed before Robot's constructor
 * body creates the modules, so do NOT pass module pointers in Robot.h.
 * Declare it plain and Bind() after the modules exist:
 *
 *   // Robot.h
 *   RobotCalibration m_calibration;
 *
 *   // Robot.cpp, after all modules are created, before Init():
 *   m_calibration.Bind(swerveDrive, odometry, funnelModule, intakeModule,
 *                      shooterModule, turretModule, basketModule);
 *   m_calibration.Init();
 *
 * Also add one accessor to Pathing/CTRESwerveDrive.h (public section) so the
 * swerve tests can drive robot-relative and read module state:
 *
 *   TunerSwerveDrivetrain& GetDrivetrain() { return swerveDrive; }
 */

#pragma once

#include "Sim/BananaCalibrationAgent.h"

#include <networktables/NetworkTableInstance.h>
#include <ctre/phoenix6/TalonFX.hpp>

#include "Constants.h"
#include "Pathing/CTRESwerveDrive.h"

#include "Modules/FunnelModule.h"
#include "Modules/IntakeModule.h"
#include "Modules/ShooterModule.h"
#include "Modules/NewTurretModule.h"
#include "Modules/NetworkTableModule.h"
#include "Modules/BasketModule.h"

class RobotCalibration
{
public:
    RobotCalibration();

    /** Call once after Robot creates every module, before Init(). */
    void Bind(Pathing::CTRESwerveDrive* swerveDrive, Pathing::Odometry* odometry,
              Modules::FunnelModule* funnelModule, Modules::IntakeModule* intakeModule,
              Modules::ShooterModule* shooterModule, Modules::NewTurretModule* turretModule,
              Modules::BasketModule* basketModule);

    /** Starts the NT4 /BananaCal v2 server, binds SafeStop, registers all tests. */
    void Init(nt::NetworkTableInstance ntInst = nt::NetworkTableInstance::GetDefault());

    /** Call every cycle in Robot::RobotPeriodic(), in all modes. */
    void Periodic();

    /** Call in Robot::DisabledInit() (and optionally AutonomousInit() / TeleopInit()). */
    void DisabledInit();

    FRCBananaSim::RobotIntegration::BananaCalibrationAgent& Agent() { return m_calAgent; }

private:
    enum class ActiveTarget { None, Intake, IntakePivot, Shooter, Turret, Swerve, Basket, Funnel };

    void RegisterTests();
    void RegisterSwerveTests();
    void RegisterMechanismTests();
    void SafeStopAll();
    void PopulateSample(FRCBananaSim::RobotIntegration::CalibrationLogSample& outSample);
    void PopulateSwerveSample(FRCBananaSim::RobotIntegration::CalibrationLogSample& outSample);
    void DriveSwerve(double vxMps, double vyMps, double omegaRadps);

    Pathing::CTRESwerveDrive* swerveDrive = nullptr;
    Pathing::Odometry* odometry = nullptr;

    Modules::FunnelModule* funnelModule = nullptr;
    Modules::IntakeModule* intakeModule = nullptr;
    Modules::ShooterModule* shooterModule = nullptr;
    Modules::NewTurretModule* turretModule = nullptr;
    Modules::BasketModule* basketModule = nullptr;

    // Read-only signal handles for mechanism sample logging (module motors are
    // private; these only read voltage/position/velocity/current, never command).
    ctre::phoenix6::hardware::TalonFX m_frontIntakeMotor{
        Constants::Intake::FRONT_INTAKE_ID, Constants::CANIVOUR_NAME};
    ctre::phoenix6::hardware::TalonFX m_leftPivotMotor{
        Constants::Intake::LEFT_PIVOT_ID, Constants::CANIVOUR_NAME};
    ctre::phoenix6::hardware::TalonFX m_shooterMotor{
        Constants::Shooter::SHOOTER_ID, Constants::CANIVOUR_NAME};
    ctre::phoenix6::hardware::TalonFX m_funnelMotor{
        Constants::Funnel::FUNNEL_MOTOR_ID, Constants::CANIVOUR_NAME};
    ctre::phoenix6::hardware::TalonFX m_turretMotor{
        Constants::Turret::turretID, Constants::CANIVOUR_NAME};

    ActiveTarget m_activeTarget = ActiveTarget::None;
    FRCBananaSim::RobotIntegration::BananaCalibrationAgent m_calAgent;
};
