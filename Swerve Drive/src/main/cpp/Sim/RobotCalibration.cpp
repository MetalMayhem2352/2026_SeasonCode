/**
 * @file RobotCalibration.cpp
 * @brief BananaSim calibration tests for Raven: prebuilt swerve tests plus
 * mechanism tests that call the season-code modules directly.
 */

#include "Sim/RobotCalibration.h"

#include <frc/DriverStation.h>
#include <frc/RobotBase.h>
#include <frc/RobotController.h>
#include <frc/Timer.h>

#include <algorithm>
#include <cmath>
#include <numbers>

using namespace FRCBananaSim::RobotIntegration;

namespace
{
    constexpr double kTwoPi = 2.0 * std::numbers::pi;

    // ---- Swerve calibration sequence (ramped) ----
    // Each row: {durationS, vxScale, vyScale, omegaScale}
    constexpr double kSwervePhases[][4] = {
        {0.5, 0.0, 0.0, 0.0},   // settle
        {2.0, 1.0, 0.0, 0.0},   // forward
        {0.5, 0.0, 0.0, 0.0},   // coast
        {2.0, -1.0, 0.0, 0.0},  // backward
        {0.5, 0.0, 0.0, 0.0},
        {2.0, 0.0, 0.7, 0.0},   // strafe left
        {0.5, 0.0, 0.0, 0.0},
        {2.0, 0.0, 0.0, 1.0},   // rotate CCW
        {0.5, 0.0, 0.0, 0.0},
        {2.0, 0.0, 0.0, -1.0},  // rotate CW
        {1.0, 0.0, 0.0, 0.0},   // final coast
    };
    constexpr double kSwerveSequenceS = 13.5;

    // ---- Steer-step sequence (sharp 90-degree direction steps, no ramp) ----
    // Each row: {durationS, vxScale, vyScale}
    constexpr double kSteerStepPhases[][3] = {
        {0.5, 0.0, 0.0},
        {1.25, 1.0, 0.0},
        {1.25, 0.0, 1.0},
        {1.25, -1.0, 0.0},
        {1.25, 0.0, -1.0},
        {1.25, 1.0, 0.0},
        {1.25, 0.0, 1.0},
        {1.25, -1.0, 0.0},
        {1.25, 0.0, -1.0},
        {1.0, 0.0, 0.0},
    };
    constexpr double kSteerStepSequenceS = 11.5;

    void SwerveCommandForTime(double t, double driveSpeedMps, double rotationRadps,
                              double& vxMps, double& vyMps, double& omegaRadps)
    {
        vxMps = vyMps = omegaRadps = 0.0;
        double phaseStart = 0.0;
        for (const auto& phase : kSwervePhases)
        {
            if (t < phaseStart + phase[0])
            {
                const double phaseT = t - phaseStart;
                const double edge = std::min({1.0, phaseT / 0.3, (phase[0] - phaseT) / 0.3});
                const double ramp = edge <= 0.0 ? 0.0 : edge * edge * (3.0 - 2.0 * edge);
                vxMps = phase[1] * driveSpeedMps * ramp;
                vyMps = phase[2] * driveSpeedMps * ramp;
                omegaRadps = phase[3] * rotationRadps * ramp;
                return;
            }
            phaseStart += phase[0];
        }
    }

    void SteerStepCommandForTime(double t, double driveSpeedMps, double& vxMps, double& vyMps)
    {
        vxMps = vyMps = 0.0;
        double phaseStart = 0.0;
        for (const auto& phase : kSteerStepPhases)
        {
            if (t < phaseStart + phase[0])
            {
                vxMps = phase[1] * driveSpeedMps;
                vyMps = phase[2] * driveSpeedMps;
                return;
            }
            phaseStart += phase[0];
        }
    }

    void FillMechSample(CalibrationLogSample& out, ctre::phoenix6::hardware::TalonFX& motor)
    {
        out.mechCmd.SetVoltage(motor.GetMotorVoltage().GetValueAsDouble());
        out.mechPosSI = motor.GetPosition().GetValueAsDouble() * kTwoPi;
        out.mechVelSI = motor.GetVelocity().GetValueAsDouble() * kTwoPi;
        out.mechCurrentA = motor.GetStatorCurrent().GetValueAsDouble();
        out.totalCurrentA = std::abs(out.mechCurrentA);
    }

    CalibrationActionSpec MakeSpec(const char* actionId, const char* displayName,
                                   const char* subsystem, const char* category,
                                   const char* mechanism, LogTestType testType)
    {
        CalibrationActionSpec spec;
        spec.actionId = actionId;
        spec.displayName = displayName;
        spec.subsystem = subsystem;
        spec.targetCategory = category;
        spec.targetMechanism = mechanism;
        spec.testType = testType;
        spec.measuredData = {"battery_voltage_v", "motor_voltage_v", "stator_current_a",
                             "mech_pos_si", "mech_vel_si"};
        spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
            "heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout"));
        return spec;
    }
} // namespace

RobotCalibration::RobotCalibration()
    : m_calAgent("Raven", frc::RobotBase::IsSimulation())
{
}

void RobotCalibration::Bind(Pathing::CTRESwerveDrive* swerve, Pathing::Odometry* odo,
                            Modules::FunnelModule* funnel, Modules::IntakeModule* intake,
                            Modules::ShooterModule* shooter, Modules::NewTurretModule* turret,
                            Modules::BasketModule* basket)
{
    swerveDrive = swerve;
    odometry = odo;
    funnelModule = funnel;
    intakeModule = intake;
    shooterModule = shooter;
    turretModule = turret;
    basketModule = basket;
}

void RobotCalibration::Init(nt::NetworkTableInstance ntInst)
{
    m_calAgent.StartWithDefaultNT4Server(ntInst);
    m_calAgent.SetSafeStopCallback([this]() { SafeStopAll(); });
    RegisterTests();
}

void RobotCalibration::Periodic()
{
    // Intake pivot PID only runs inside IntakeModule::Update().
    if (m_activeTarget == ActiveTarget::IntakePivot && intakeModule)
    {
        intakeModule->Update();
    }

    const double nowS = frc::Timer::GetFPGATimestamp().value();
    const bool isCalibrationModeActive =
        frc::DriverStation::IsEnabled() && frc::DriverStation::IsTest();
    const bool fmsAttached = frc::DriverStation::IsFMSAttached();

    m_calAgent.Periodic(
        nowS,
        isCalibrationModeActive,
        fmsAttached,
        [this](CalibrationLogSample& sample) { PopulateSample(sample); });
}

void RobotCalibration::DisabledInit()
{
    m_calAgent.ForceDisarm("Robot disabled");
}

void RobotCalibration::DriveSwerve(double vxMps, double vyMps, double omegaRadps)
{
    if (!swerveDrive)
    {
        return;
    }
    // Robot-relative on purpose: Move() is field-centric, which would rotate
    // the test directions with heading. Same open-loop voltage / steer
    // position request types as Move().
    swerveDrive->GetDrivetrain().SetControl(
        ctre::phoenix6::swerve::requests::RobotCentric{}
            .WithVelocityX(units::meters_per_second_t{vxMps})
            .WithVelocityY(units::meters_per_second_t{vyMps})
            .WithRotationalRate(units::radians_per_second_t{omegaRadps})
            .WithDriveRequestType(ctre::phoenix6::swerve::DriveRequestType::OpenLoopVoltage)
            .WithSteerRequestType(ctre::phoenix6::swerve::SteerRequestType::Position));
}

void RobotCalibration::SafeStopAll()
{
    DriveSwerve(0.0, 0.0, 0.0);
    if (funnelModule) funnelModule->UpdateState(funnelModule->Idle);
    if (intakeModule)
    {
        intakeModule->UpdateState(intakeModule->Idle);
        intakeModule->SetPivot(intakeModule->IdleMotors);
    }
    if (shooterModule) shooterModule->Stop();
    if (turretModule) turretModule->UpdateState(turretModule->Idle);
    if (basketModule) basketModule->UpdateState(basketModule->Idle);
}

void RobotCalibration::PopulateSwerveSample(CalibrationLogSample& outSample)
{
    if (!swerveDrive)
    {
        return;
    }
    auto& drivetrain = swerveDrive->GetDrivetrain();
    const auto state = drivetrain.GetState();
    const double wheelRadiusM = units::meter_t{TunerConstants::kWheelRadius}.value();

    outSample.totalCurrentA = 0.0;
    for (int i = 0; i < 4; ++i)
    {
        auto& steerMotor = drivetrain.GetModule(i).GetSteerMotor();
        auto& driveMotor = drivetrain.GetModule(i).GetDriveMotor();
        outSample.steerCmds[i].SetVoltage(steerMotor.GetMotorVoltage().GetValueAsDouble());
        outSample.driveCmds[i].SetVoltage(driveMotor.GetMotorVoltage().GetValueAsDouble());
        outSample.steerPosRad[i] = state.ModuleStates[i].angle.Radians().value();
        outSample.steerVelRadps[i] =
            steerMotor.GetVelocity().GetValueAsDouble() * kTwoPi /
            TunerConstants::kSteerGearRatio.value();
        outSample.drivePosRad[i] =
            driveMotor.GetPosition().GetValueAsDouble() * kTwoPi /
            TunerConstants::kDriveGearRatio.value();
        outSample.driveVelRadps[i] = state.ModuleStates[i].speed.value() / wheelRadiusM;
        outSample.steerCurrentA[i] = steerMotor.GetStatorCurrent().GetValueAsDouble();
        outSample.driveCurrentA[i] = driveMotor.GetStatorCurrent().GetValueAsDouble();
        outSample.totalCurrentA +=
            std::abs(outSample.steerCurrentA[i]) + std::abs(outSample.driveCurrentA[i]);
    }
    outSample.chassisX_m = state.Pose.X().value();
    outSample.chassisY_m = state.Pose.Y().value();
    outSample.chassisYawRad = state.Pose.Rotation().Radians().value();
    outSample.chassisVxMps = state.Speeds.vx.value();
    outSample.chassisVyMps = state.Speeds.vy.value();
    outSample.chassisOmegaRadps = state.Speeds.omega.value();
}

void RobotCalibration::PopulateSample(CalibrationLogSample& outSample)
{
    outSample.batteryVoltageV = frc::RobotController::GetBatteryVoltage().value();

    switch (m_activeTarget)
    {
    case ActiveTarget::Swerve:
        PopulateSwerveSample(outSample);
        break;
    case ActiveTarget::Intake:
        FillMechSample(outSample, m_frontIntakeMotor);
        break;
    case ActiveTarget::IntakePivot:
        FillMechSample(outSample, m_leftPivotMotor);
        break;
    case ActiveTarget::Shooter:
        FillMechSample(outSample, m_shooterMotor);
        break;
    case ActiveTarget::Funnel:
        FillMechSample(outSample, m_funnelMotor);
        break;
    case ActiveTarget::Turret:
        FillMechSample(outSample, m_turretMotor);
        // Turret position/velocity in mechanism radians, using your conversion.
        outSample.mechPosSI = m_turretMotor.GetPosition().GetValueAsDouble() *
                              Constants::Turret::MOTOR_TICKS_PER_DEGREE *
                              Constants::DEGREES_TO_RADIANS;
        outSample.mechVelSI = m_turretMotor.GetVelocity().GetValueAsDouble() *
                              Constants::Turret::MOTOR_TICKS_PER_DEGREE *
                              Constants::DEGREES_TO_RADIANS;
        break;
    case ActiveTarget::Basket:
    case ActiveTarget::None:
    default:
        break;
    }
}

void RobotCalibration::RegisterTests()
{
    RegisterSwerveTests();
    RegisterMechanismTests();
}

void RobotCalibration::RegisterSwerveTests()
{
    if (!swerveDrive)
    {
        return;
    }

    // ---- Full swerve calibration ----
    {
        CalibrationActionSpec spec = MakeSpec(
            "swerve_calibration", "Swerve Calibration", "swerve", "swerve",
            "SwerveDrive", LogTestType::FullSwerve);
        spec.stageLabel = "Swerve";
        spec.description =
            "Default swerve excitation: drive forward/back, strafe, and rotate both "
            "ways through the drivetrain, with coast gaps between phases.";
        spec.purpose =
            "Fit steer inertia/scrub, drive friction, tire grip, and rolling resistance.";
        spec.requiredSetup = "Robot on carpet with about 3 m x 3 m clear. Wheels on the ground.";
        spec.hazards = "Robot drives and rotates on its own; keep the area clear.";
        spec.expectedMotionSummary =
            "13.5 s: settle, forward, coast, backward, coast, strafe, coast, "
            "rotate CCW, coast, rotate CW, coast.";
        spec.measuredData = {"steer_cmd_volts", "drive_cmd_volts", "steer_pos_rad",
                             "steer_vel_rad_s", "drive_pos_rad", "drive_vel_rad_s",
                             "steer_current_a", "drive_current_a", "chassis_pose",
                             "chassis_velocity", "battery_voltage_v"};
        spec.minDurationS = kSwerveSequenceS;
        spec.maxDurationS = 20.0;
        spec.defaultLimits.maxAbsCurrentA = 180.0;
        spec.defaultLimits.maxAbsSteerVoltageV = 16.0;
        spec.defaultLimits.maxAbsDriveVoltageV = 16.0;
        spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
            "driveSpeedMps", 1.0, 0.2, 2.5, "m/s", "Translation speed for drive/strafe phases"));
        spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
            "rotationRadps", 1.0, 0.2, 3.0, "rad/s", "Rotation speed for rotate phases"));

        m_calAgent.RegisterTest(
            spec,
            [this](const ParsedActionArgs&, const CalibrationHardwareState&) {
                m_activeTarget = ActiveTarget::Swerve;
                DriveSwerve(0.0, 0.0, 0.0);
            },
            [this](double t, const ParsedActionArgs& args, const CalibrationHardwareState&) {
                double vx = 0.0, vy = 0.0, omega = 0.0;
                SwerveCommandForTime(t, args.GetDouble("driveSpeedMps", 1.0),
                                     args.GetDouble("rotationRadps", 1.0), vx, vy, omega);
                DriveSwerve(vx, vy, omega);
            },
            [this]() {
                m_activeTarget = ActiveTarget::None;
                SafeStopAll();
            },
            [](double t, const ParsedActionArgs&, const CalibrationHardwareState&) {
                return t >= kSwerveSequenceS;
            });
    }

    // ---- Steer step (overshoot) ----
    {
        CalibrationActionSpec spec = MakeSpec(
            "swerve_steer_step", "Swerve Steer Step (Overshoot)", "swerve", "swerve",
            "SwerveDrive", LogTestType::SteerScrub);
        spec.stageLabel = "Swerve";
        spec.description =
            "If your sim modules overshoot or steer much faster than the real robot, "
            "run this prebuilt test on the real robot and fit it in "
            "CalibrationConfigurator: the fitted steer inertia, scrub, and friction "
            "values let you fix BananaSim's steer values to match your modules. It "
            "does not tune your robot PID, and it cannot remove overshoot caused by "
            "Phoenix sim's 20 ms voltage hold.";
        spec.purpose =
            "Isolate steer azimuth inertia, carpet scrub, and bearing friction from "
            "sharp 90-degree module target steps under load.";
        spec.requiredSetup = "Robot on carpet with about 2 m x 2 m clear. Wheels on the ground.";
        spec.hazards = "Robot steps between drive directions on its own; keep the area clear.";
        spec.expectedMotionSummary =
            "11.5 s: settle, then forward/strafe/back/strafe direction steps twice "
            "at low speed with no ramping, then coast.";
        spec.measuredData = {"steer_cmd_volts", "drive_cmd_volts", "steer_pos_rad",
                             "steer_vel_rad_s", "drive_pos_rad", "drive_vel_rad_s",
                             "steer_current_a", "drive_current_a", "chassis_pose",
                             "chassis_velocity", "battery_voltage_v"};
        spec.minDurationS = kSteerStepSequenceS;
        spec.maxDurationS = 20.0;
        spec.defaultLimits.maxAbsCurrentA = 180.0;
        spec.defaultLimits.maxAbsSteerVoltageV = 16.0;
        spec.defaultLimits.maxAbsDriveVoltageV = 16.0;
        spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
            "driveSpeedMps", 0.6, 0.2, 1.5, "m/s", "Translation speed during direction steps"));

        m_calAgent.RegisterTest(
            spec,
            [this](const ParsedActionArgs&, const CalibrationHardwareState&) {
                m_activeTarget = ActiveTarget::Swerve;
                DriveSwerve(0.0, 0.0, 0.0);
            },
            [this](double t, const ParsedActionArgs& args, const CalibrationHardwareState&) {
                double vx = 0.0, vy = 0.0;
                SteerStepCommandForTime(t, args.GetDouble("driveSpeedMps", 0.6), vx, vy);
                DriveSwerve(vx, vy, 0.0);
            },
            [this]() {
                m_activeTarget = ActiveTarget::None;
                SafeStopAll();
            },
            [](double t, const ParsedActionArgs&, const CalibrationHardwareState&) {
                return t >= kSteerStepSequenceS;
            });
    }
}

void RobotCalibration::RegisterMechanismTests()
{
    // ---- Intake rollers: Intaking for 2 s, then coast ----
    if (intakeModule)
    {
        CalibrationActionSpec spec = MakeSpec(
            "intake_roller_step", "Intake Roller Step", "mechanisms.FrontIntake",
            "intake", "FrontIntake", LogTestType::Intake);
        spec.description = "Runs IntakeModule Intaking state, then coasts.";
        spec.purpose = "Fit intake roller inertia, friction, and damping.";
        spec.requiredSetup = "Intake clear; no game piece in path.";
        spec.hazards = "Spinning rollers; keep hands clear.";
        spec.expectedMotionSummary = "Rollers spin up for 2 s, then coast down.";
        spec.maxDurationS = 6.0;
        spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
            "durationS", 4.0, 2.5, 5.0, "s", "Planned test duration"));

        m_calAgent.RegisterTest(
            spec,
            [this](const ParsedActionArgs&, const CalibrationHardwareState&) {
                m_activeTarget = ActiveTarget::Intake;
            },
            [this](double t, const ParsedActionArgs&, const CalibrationHardwareState&) {
                intakeModule->UpdateState(
                    t < 2.0 ? intakeModule->Intaking : intakeModule->Idle);
            },
            [this]() {
                m_activeTarget = ActiveTarget::None;
                SafeStopAll();
            });
    }

    // ---- Intake pivot: Down -> Up -> Half, 2 s each ----
    if (intakeModule)
    {
        CalibrationActionSpec spec = MakeSpec(
            "intake_pivot_sweep", "Intake Pivot Sweep", "mechanisms.IntakePivot",
            "intake", "IntakePivot", LogTestType::Arm);
        spec.description = "Steps IntakeModule pivot Down, Up, then Half.";
        spec.purpose = "Fit pivot inertia, friction, and gravity load.";
        spec.requiredSetup = "Intake pivot clear of bumpers and game pieces.";
        spec.hazards = "Pivot swings under PID; keep hands clear.";
        spec.expectedMotionSummary = "Pivot moves Down (2 s), Up (2 s), Half (2 s).";
        spec.maxDurationS = 10.0;
        spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
            "durationS", 6.0, 6.0, 6.0, "s", "Planned test duration"));

        m_calAgent.RegisterTest(
            spec,
            [this](const ParsedActionArgs&, const CalibrationHardwareState&) {
                m_activeTarget = ActiveTarget::IntakePivot;
            },
            [this](double t, const ParsedActionArgs&, const CalibrationHardwareState&) {
                intakeModule->SetPivot(
                    t < 2.0 ? intakeModule->Down
                            : (t < 4.0 ? intakeModule->Up : intakeModule->Half));
            },
            [this]() {
                m_activeTarget = ActiveTarget::None;
                SafeStopAll();
            });
    }

    // ---- Shooter: ShootAtDistance spin-up, then coast ----
    if (shooterModule)
    {
        CalibrationActionSpec spec = MakeSpec(
            "shooter_spinup", "Shooter Spin-Up", "mechanisms.Flywheel",
            "flywheel", "Flywheel", LogTestType::Flywheel);
        spec.description = "Runs ShooterModule::ShootAtDistance(), then coasts.";
        spec.purpose = "Fit flywheel inertia, friction, and damping.";
        spec.requiredSetup = "No game piece loaded; shooter pointed somewhere safe.";
        spec.hazards = "Flywheel spins up; keep clear.";
        spec.expectedMotionSummary = "Flywheel spins up for 2 s, then coasts down.";
        spec.maxDurationS = 8.0;
        spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
            "power", 0.6, 0.1, 1.0, "", "ShootAtDistance argument (your shooterPower)"));
        spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
            "durationS", 5.0, 3.0, 7.0, "s", "Planned test duration"));

        m_calAgent.RegisterTest(
            spec,
            [this](const ParsedActionArgs&, const CalibrationHardwareState&) {
                m_activeTarget = ActiveTarget::Shooter;
            },
            [this](double t, const ParsedActionArgs& args, const CalibrationHardwareState&) {
                if (t < 2.0)
                {
                    shooterModule->ShootAtDistance(
                        static_cast<float>(args.GetDouble("power", 0.6)));
                }
                else
                {
                    shooterModule->Stop();
                }
            },
            [this]() {
                m_activeTarget = ActiveTarget::None;
                SafeStopAll();
            });
    }

    // ---- Funnel: Feed for 2 s, then coast ----
    if (funnelModule)
    {
        CalibrationActionSpec spec = MakeSpec(
            "funnel_feed_step", "Funnel Feed Step", "mechanisms.Funnel",
            "intake", "Funnel", LogTestType::Intake);
        spec.description = "Runs FunnelModule Feed state, then coasts.";
        spec.purpose = "Fit funnel roller inertia, friction, and damping.";
        spec.requiredSetup = "Funnel clear; no game piece in path.";
        spec.hazards = "Spinning funnel roller; keep hands clear.";
        spec.expectedMotionSummary = "Funnel spins up for 2 s, then coasts down.";
        spec.maxDurationS = 6.0;
        spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
            "durationS", 4.0, 2.5, 5.0, "s", "Planned test duration"));

        m_calAgent.RegisterTest(
            spec,
            [this](const ParsedActionArgs&, const CalibrationHardwareState&) {
                m_activeTarget = ActiveTarget::Funnel;
            },
            [this](double t, const ParsedActionArgs&, const CalibrationHardwareState&) {
                funnelModule->UpdateState(t < 2.0 ? funnelModule->Feed : funnelModule->Idle);
            },
            [this]() {
                m_activeTarget = ActiveTarget::None;
                SafeStopAll();
            });
    }

    // ---- Turret: Rotate to +angle, then -angle, then center ----
    if (turretModule)
    {
        CalibrationActionSpec spec = MakeSpec(
            "turret_sweep", "Turret Sweep", "mechanisms.Turret",
            "arm", "Turret", LogTestType::Arm);
        spec.description = "Steps NewTurretModule::Rotate() to +angle, -angle, center.";
        spec.purpose = "Fit turret inertia, friction, and damping.";
        spec.requiredSetup = "Turret rotation clear of everything.";
        spec.hazards = "Turret rotates under PID; keep clear.";
        spec.expectedMotionSummary = "Turret moves +angle (2 s), -angle (2 s), center (2 s).";
        spec.maxDurationS = 10.0;
        spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
            "angleDeg", 45.0, 10.0, 80.0, "deg", "Turret step angle"));
        spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
            "durationS", 6.0, 6.0, 6.0, "s", "Planned test duration"));

        m_calAgent.RegisterTest(
            spec,
            [this](const ParsedActionArgs&, const CalibrationHardwareState&) {
                m_activeTarget = ActiveTarget::Turret;
            },
            [this](double t, const ParsedActionArgs& args, const CalibrationHardwareState&) {
                const double angle = args.GetDouble("angleDeg", 45.0);
                turretModule->Rotate(t < 2.0 ? angle : (t < 4.0 ? -angle : 0.0));
            },
            [this]() {
                m_activeTarget = ActiveTarget::None;
                SafeStopAll();
            });
    }
}
