// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonTrackedTarget;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

import com.studica.frc.AHRS;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class Robot extends TimedRobot {

  private final Joystick m_driverController = new Joystick(0);

  private final SparkMax m_leftLeader = new SparkMax(1, MotorType.kBrushless);
  private final SparkMax m_leftFollower = new SparkMax(2, MotorType.kBrushless);
  private final SparkMax m_rightLeader = new SparkMax(3, MotorType.kBrushless);
  private final SparkMax m_rightFollower = new SparkMax(4, MotorType.kBrushless);

  private final DifferentialDrive m_drive = new DifferentialDrive(m_leftLeader, m_rightLeader);

  private final AHRS m_gyro = new AHRS(AHRS.NavXComType.kMXP_SPI);

  private final RelativeEncoder m_leftEncoder = m_leftLeader.getEncoder();
  private final RelativeEncoder m_rightEncoder = m_rightLeader.getEncoder();

  private static final double ENCODER_REVS_PER_METER = 20.0;

  private double m_targetRotationDeg = 0;
  private boolean m_rotationHoldActive = false;
  private final PIDController m_rotationPid = new PIDController(0.02, 0.0, 0.001);

  private double m_targetPositionMeters = 0;
  private boolean m_positionHoldActive = false;
  private final PIDController m_positionPid = new PIDController(0.5, 0.0, 0.0);

  private static final double MAX_HOLD_OUTPUT = 0.5;
  private static final double TELEOP_MAX_OUTPUT = 0.85;

  private static final double APRILTAG_TURN_KP = 0.03;
  private static final double APRILTAG_MAX_TURN = 0.6;
  private static final PhotonCamera cam = new PhotonCamera("Pi Kamera");

  public Robot() {
    m_rotationPid.setTolerance(2.0);
    m_positionPid.setTolerance(0.02);
  }

  @Override
  public void robotInit() {
    SparkMaxConfig globalConfig = new SparkMaxConfig();
    globalConfig.smartCurrentLimit(30, 45);
    globalConfig.idleMode(SparkBaseConfig.IdleMode.kBrake);
    globalConfig.openLoopRampRate(0.25);
    globalConfig.voltageCompensation(12.0);

    SparkMaxConfig leftLeaderConfig = new SparkMaxConfig();
    leftLeaderConfig.apply(globalConfig);

    SparkMaxConfig leftFollowerConfig = new SparkMaxConfig();
    leftFollowerConfig.apply(globalConfig);
    leftFollowerConfig.follow(m_leftLeader);

    SparkMaxConfig rightLeaderConfig = new SparkMaxConfig();
    rightLeaderConfig.apply(globalConfig);
    rightLeaderConfig.inverted(true);

    SparkMaxConfig rightFollowerConfig = new SparkMaxConfig();
    rightFollowerConfig.apply(globalConfig);
    rightFollowerConfig.follow(m_rightLeader);

    m_leftLeader.configure(leftLeaderConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    m_leftFollower.configure(leftFollowerConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    m_rightLeader.configure(rightLeaderConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    m_rightFollower.configure(rightFollowerConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  /**
   * Runs every 20ms in ALL modes. Best place for SmartDashboard updates
   * so you can always see sensor data regardless of robot mode.
   */
  @Override
  public void robotPeriodic() {
    SmartDashboard.putNumber("Gyro Angle", m_gyro.getAngle());
    SmartDashboard.putNumber("Gyro Yaw", m_gyro.getYaw());
    SmartDashboard.putNumber("Left Encoder (revs)", m_leftEncoder.getPosition());
    SmartDashboard.putNumber("Right Encoder (revs)", m_rightEncoder.getPosition());

    double avgRevs = (m_leftEncoder.getPosition() + m_rightEncoder.getPosition()) / 2.0;
    SmartDashboard.putNumber("Avg Position (m)", avgRevs / ENCODER_REVS_PER_METER);

    SmartDashboard.putBoolean("Rotation Hold Active", m_rotationHoldActive);
    SmartDashboard.putBoolean("Position Hold Active", m_positionHoldActive);

    var result = cam.getLatestResult();
    boolean hasTargets = result.hasTargets();
    SmartDashboard.putBoolean("Has Target", hasTargets);

    if (hasTargets) {
      PhotonTrackedTarget bestTarget = result.getBestTarget();
      SmartDashboard.putNumber("Target Yaw", bestTarget.getYaw());
      SmartDashboard.putNumber("Target Pitch", bestTarget.getPitch());
      SmartDashboard.putNumber("Target Area", bestTarget.getArea());
      SmartDashboard.putNumber("Target ID", bestTarget.getFiducialId());
    }
  }

  @Override
  public void teleopPeriodic() {
    double leftTrigger = m_driverController.getRawAxis(2);
    double rightTrigger = m_driverController.getRawAxis(3);

    double throttle = rightTrigger - leftTrigger;
    throttle = MathUtil.applyDeadband(throttle, 0.1);
    throttle = MathUtil.clamp(throttle, -TELEOP_MAX_OUTPUT, TELEOP_MAX_OUTPUT);

    double turn;
    boolean isTracking = false;

    if (m_driverController.getRawButton(5)) {
      var result = cam.getLatestResult();
      if (result.hasTargets()) {
        PhotonTrackedTarget target = result.getBestTarget();
        double yaw = target.getYaw();

        turn = MathUtil.clamp(APRILTAG_TURN_KP * yaw, -APRILTAG_MAX_TURN, APRILTAG_MAX_TURN);
        isTracking = true;
      } else {
        turn = 0;
      }
    } else {
      turn = MathUtil.applyDeadband(m_driverController.getRawAxis(0), 0.1);
      turn = MathUtil.clamp(turn, -TELEOP_MAX_OUTPUT, TELEOP_MAX_OUTPUT);
    }

    SmartDashboard.putBoolean("Vision Tracking", isTracking);
    m_drive.arcadeDrive(throttle, turn, !isTracking);
  }

  @Override
  public void testInit() {
    m_rotationHoldActive = false;
    m_positionHoldActive = false;
  }

  @Override
  public void testPeriodic() {
    if (m_driverController.getRawButtonPressed(1)) {
      m_targetRotationDeg = m_gyro.getAngle();
      m_rotationHoldActive = true;
      m_positionHoldActive = false;
    }

    if (m_driverController.getRawButtonPressed(2)) {
      double avgRevs = (m_leftEncoder.getPosition() + m_rightEncoder.getPosition()) / 2.0;
      m_targetPositionMeters = (avgRevs / ENCODER_REVS_PER_METER) + 0.5;
      m_positionHoldActive = true;
      m_rotationHoldActive = false;
    }

    if (m_rotationHoldActive) {
      double output = MathUtil.clamp(
              m_rotationPid.calculate(m_gyro.getAngle(), m_targetRotationDeg),
              -MAX_HOLD_OUTPUT,
              MAX_HOLD_OUTPUT);
      m_drive.arcadeDrive(0, -output, false);

      SmartDashboard.putNumber("Rotation Target", m_targetRotationDeg);
      SmartDashboard.putNumber("Rotation Error", m_rotationPid.getPositionError());
    } else if (m_positionHoldActive) {
      double avgRevs = (m_leftEncoder.getPosition() + m_rightEncoder.getPosition()) / 2.0;
      double currentMeters = avgRevs / ENCODER_REVS_PER_METER;
      double output = MathUtil.clamp(
              m_positionPid.calculate(currentMeters, m_targetPositionMeters),
              -MAX_HOLD_OUTPUT,
              MAX_HOLD_OUTPUT);
      m_drive.arcadeDrive(output, 0, false);

      SmartDashboard.putNumber("Position Target (m)", m_targetPositionMeters);
      SmartDashboard.putNumber("Position Current (m)", currentMeters);
      SmartDashboard.putNumber("Position Error (m)", m_positionPid.getPositionError());
    } else {
      m_drive.stopMotor();
    }
  }
}
