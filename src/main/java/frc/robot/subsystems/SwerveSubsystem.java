// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot.subsystems;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.OperatorConstants;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
// 1. Add import at the top:
import edu.wpi.first.wpilibj.smartdashboard.Field2d;

public class SwerveSubsystem extends SubsystemBase {
  // 2. Add field inside SwerveSubsystem:
  private final Field2d field = new Field2d();
  // Shared Module Hardware Constants (Adjust once here for all modules)
  private static final double WHEEL_DIAMETER_METERS = 0.1016; // 4 inches
  private static final double DRIVE_GEAR_RATIO = 6.75; // e.g., SDS MK4i L2
  private static final double MAX_SPEED_METERS_PER_SEC = 4.5;
  private static final boolean DRIVE_INVERTED = false;
  private static final boolean TURN_INVERTED = true;

  // Pigeon 2.0 on CAN ID 1
  private final Pigeon2 gyro = new Pigeon2(1);

  // Module locations relative to center of robot (meters)
  private final Translation2d frontLeftLocation = new Translation2d(0.3, 0.3);
  private final Translation2d frontRightLocation = new Translation2d(0.3, -0.3);
  private final Translation2d backLeftLocation = new Translation2d(-0.3, 0.3);
  private final Translation2d backRightLocation = new Translation2d(-0.3, -0.3);

  // Call createModule(driveId, turnId, cancoderId, offset) for each corner
  // Note: Your IDs are (Drive, Turn, CANcoder) -> (2, 4, 3), (5, 7, 6), (8, 10,
  // 9), (11, 13, 12)
  // Parameters: (driveId, turnId, cancoderId, offset, turnInverted,
  // driveInverted)
  private final SwerveModule frontLeft = createModule(2, 4, 3, 0.0263671875, true, true); // Flipped to match CANcoder
  private final SwerveModule frontRight = createModule(5, 7, 6, 0.1474609375, true, true);
  private final SwerveModule backLeft = createModule(8, 10, 9, 0.08056640625, true, false);
  private final SwerveModule backRight = createModule(11, 13, 12, -0.4638671875, true, false);

  private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(
      frontLeftLocation, frontRightLocation, backLeftLocation, backRightLocation);

  private final SwerveDriveOdometry odometry;

  public SwerveSubsystem() {
    gyro.getConfigurator().apply(new Pigeon2Configuration());
    gyro.reset();

    odometry = new SwerveDriveOdometry(
        kinematics,
        getHeading(),
        getModulePositions());
    // ---> ADD LINE 3 RIGHT HERE (Inside the constructor) <---
    SmartDashboard.putData("Field", field);
  }

  /**
   * Helper function to build any SwerveModule by passing only its CAN IDs and
   * zero offset.
   */

  public SwerveModule createModule(
      int driveCanId,
      int turnCanId,
      int cancoderCanId,
      double angularOffsetRotations,
      boolean turnInverted,
      boolean driveInverted) {
    return new SwerveModule(
        driveCanId,
        turnCanId,
        cancoderCanId,
        angularOffsetRotations,
        WHEEL_DIAMETER_METERS,
        DRIVE_GEAR_RATIO,
        driveInverted,
        turnInverted, // <-- Passes the per-module inversion instead of the global constant
        MAX_SPEED_METERS_PER_SEC);
  }

  /**
   * Drives the robot using joystick velocities.
   */
  private final CommandXboxController m_driverController = new CommandXboxController(
      OperatorConstants.kDriverControllerPort);

  public void drive(double xSpeed, double ySpeed, double rotSpeed, boolean fieldRelative) {
    // 1. Check the 0.25 deadzone first
    if (m_driverController.a().getAsBoolean()) {
      setX();
      return;
    }
    if (m_driverController.b().getAsBoolean()) {
      zero();
      return;
    }

    ChassisSpeeds speeds = fieldRelative
        ? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, rotSpeed, getHeading())
        : new ChassisSpeeds(xSpeed, ySpeed, rotSpeed);

    SwerveModuleState[] moduleStates = kinematics.toSwerveModuleStates(speeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(moduleStates, MAX_SPEED_METERS_PER_SEC);

    frontLeft.setDesiredState(moduleStates[0]);
    frontRight.setDesiredState(moduleStates[1]);
    backLeft.setDesiredState(moduleStates[2]);
    backRight.setDesiredState(moduleStates[3]);
  }

  /** Stops all four modules immediately. */

  public void stopModules() {
    frontLeft.stop();
    frontRight.stop();
    backLeft.stop();
    backRight.stop();
  }

  // 2. Add setX() right below stopModules()
  /** Locks wheels into a diamond/X-stance to resist being pushed. */

  public void setX() {
    frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));// 45
    frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));// -45
    backLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));// -45
    backRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));// 45
  }

  public void zero() {
    frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(0)));// 45
    frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(0)));// -45
    backLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(0)));// -45
    backRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(0)));// 45
  }
  // public Rotation2d getHeading() {
  // return gyro.getRotation2d();
  // }

  /**
   * Drives the robot using joystick velocities.
   */
  /*
   * public void drive(double xSpeed, double ySpeed, double rotSpeed, boolean
   * fieldRelative) {
   * ChassisSpeeds speeds = fieldRelative
   * ? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, rotSpeed,
   * getHeading())
   * : new ChassisSpeeds(xSpeed, ySpeed, rotSpeed);
   * 
   * SwerveModuleState[] moduleStates = kinematics.toSwerveModuleStates(speeds);
   * SwerveDriveKinematics.desaturateWheelSpeeds(moduleStates,
   * MAX_SPEED_METERS_PER_SEC);
   * 
   * frontLeft.setDesiredState(moduleStates[0]);
   * frontRight.setDesiredState(moduleStates[1]);
   * backLeft.setDesiredState(moduleStates[2]);
   * backRight.setDesiredState(moduleStates[3]);
   * }
   * 
   * /** Stops all four modules immediately.
   */
  /*
   * public void stopModules() {
   * frontLeft.stop();
   * frontRight.stop();
   * backLeft.stop();
   * backRight.stop();
   * }
   */

  public Rotation2d getHeading() {
    return gyro.getRotation2d();
  }

  public void zeroHeading() {
    gyro.reset();
  }

  public Pose2d getPose() {
    return odometry.getPoseMeters();
  }

  public void resetOdometry(Pose2d pose) {
    odometry.resetPosition(getHeading(), getModulePositions(), pose);
  }

  private SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
        frontLeft.getPosition(),
        frontRight.getPosition(),
        backLeft.getPosition(),
        backRight.getPosition()
    };
  }

  @Override
  public void periodic() {
    odometry.update(getHeading(), getModulePositions());
    // 4. Inside periodic(), add:
    field.setRobotPose(getPose());
    // Telemetry for debugging and zeroing offsets
    SmartDashboard.putNumber("Robot Heading (Deg)", getHeading().getDegrees());
    SmartDashboard.putNumber("FL Angle (Rot)", frontLeft.getTurnAngle().getRotations());
    SmartDashboard.putNumber("FR Angle (Rot)", frontRight.getTurnAngle().getRotations());
    SmartDashboard.putNumber("BL Angle (Rot)", backLeft.getTurnAngle().getRotations());
    SmartDashboard.putNumber("BR Angle (Rot)", backRight.getTurnAngle().getRotations());
  }

  // Track simulated pose separately when running on your laptop
  private Pose2d simPose = new Pose2d();

  @Override
  public void simulationPeriodic() {
    // Convert your current desired module states back into robot speeds
    ChassisSpeeds simSpeeds = kinematics.toChassisSpeeds(
        frontLeft.getState(),
        frontRight.getState(),
        backLeft.getState(),
        backRight.getState());

    // Move the simulated robot forward over one 20ms (0.02s) loop
    simPose = new Pose2d(
        simPose.getTranslation().plus(
            new Translation2d(simSpeeds.vxMetersPerSecond * 0.02, simSpeeds.vyMetersPerSecond * 0.02)
                .rotateBy(simPose.getRotation())),
        simPose.getRotation().plus(Rotation2d.fromRadians(simSpeeds.omegaRadiansPerSecond * 0.02)));

    // Update the Field2d widget directly in simulation
    field.setRobotPose(simPose);
  }

  // =========================================================================
  // Inner SwerveModule Class (Contained in this single file)
  // =========================================================================
  public static class SwerveModule {
    private final SparkFlex driveMotor;
    private final SparkFlex turnMotor;
    private final RelativeEncoder driveEncoder;
    private final SparkClosedLoopController driveClosedLoop;
    private final CANcoder turnEncoder;

    private final StatusSignal<Angle> absolutePositionSignal;
    private final PIDController turnPID;

    public SwerveModule(
        int driveCanId,
        int turnCanId,
        int cancoderCanId,
        double angularOffsetRotations,
        double wheelDiameterMeters,
        double driveGearRatio,
        boolean driveInverted,
        boolean turnInverted,
        double maxFreeSpeedMetersPerSec) {
      driveMotor = new SparkFlex(driveCanId, MotorType.kBrushless);
      turnMotor = new SparkFlex(turnCanId, MotorType.kBrushless);
      turnEncoder = new CANcoder(cancoderCanId);

      /*
       * CANcoderConfiguration cancoderConfig = new CANcoderConfiguration();
       * cancoderConfig.MagnetSensor.MagnetOffset = angularOffsetRotations;
       * cancoderConfig.MagnetSensor.SensorDirection =
       * SensorDirectionValue.CounterClockwise_Positive;
       * turnEncoder.getConfigurator().apply(cancoderConfig);
       */
      double drivePosConversion = (Math.PI * wheelDiameterMeters) / driveGearRatio;
      double driveVelConversion = drivePosConversion / 60.0;

      // 1. Configure Drive SPARK Flex (REVLib 2026 syntax)
      SparkFlexConfig driveConfig = new SparkFlexConfig();
      driveConfig.idleMode(IdleMode.kBrake)
          .smartCurrentLimit(30)
          .inverted(driveInverted);
      driveConfig.encoder
          .positionConversionFactor(drivePosConversion)
          .velocityConversionFactor(driveVelConversion);
      driveConfig.closedLoop
          .pid(0.1, 0.0, 0.0);
      driveConfig.closedLoop.feedForward
          .kV(12.0 / maxFreeSpeedMetersPerSec); // Volts per m/s for REVLib 2026
      driveMotor.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

      driveEncoder = driveMotor.getEncoder();
      driveClosedLoop = driveMotor.getClosedLoopController();

      // 2. Configure Turn SPARK Flex
      SparkFlexConfig turnConfig = new SparkFlexConfig();
      turnConfig.idleMode(IdleMode.kBrake)
          .smartCurrentLimit(30)
          .inverted(turnInverted);
      turnMotor.configure(turnConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
      // 3. Configure CTRE CANcoder

      CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
      encoderConfig.MagnetSensor.MagnetOffset = angularOffsetRotations;
      if (turnInverted) {
        encoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
      } else {
        encoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive;
      }
      // encoderConfig.MagnetSensor.SensorDirection =
      // SensorDirectionValue.CounterClockwise_Positive;
      turnEncoder.getConfigurator().apply(encoderConfig);

      absolutePositionSignal = turnEncoder.getAbsolutePosition();
      absolutePositionSignal.setUpdateFrequency(100); // 100Hz update for smooth PID control

      // 4. Configure RIO-side Turn PID
      turnPID = new PIDController(0.5, 0.0, 0.01);
      // turnPID.enableContinuousInput(-0.5, 0.5);
      turnPID.enableContinuousInput(-Math.PI, Math.PI);
    }

    public Rotation2d getTurnAngle() {
      double rotations = absolutePositionSignal.refresh().getValueAsDouble();
      return Rotation2d.fromRotations(rotations);
    }

    public SwerveModuleState getState() {
      return new SwerveModuleState(driveEncoder.getVelocity(), getTurnAngle());
    }

    public SwerveModulePosition getPosition() {
      return new SwerveModulePosition(driveEncoder.getPosition(), getTurnAngle());
    }

    public void setDesiredState(SwerveModuleState desiredState) {
      Rotation2d currentAngle = getTurnAngle();
      desiredState.optimize(currentAngle);
      desiredState.cosineScale(currentAngle);

      driveClosedLoop.setReference(desiredState.speedMetersPerSecond, ControlType.kVelocity);
      double turnOutput = turnPID.calculate(currentAngle.getRadians(), desiredState.angle.getRadians());
      turnMotor.set(turnOutput);
    }

    public void stop() {
      driveMotor.stopMotor();
      turnMotor.stopMotor();
    }
  }
}