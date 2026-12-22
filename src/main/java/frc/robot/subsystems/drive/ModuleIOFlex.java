// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import static frc.robot.subsystems.drive.DriveConstants.*;
import static frc.robot.util.SparkUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.Constants;
import frc.robot.util.SparkIdleModeTuner;
import frc.robot.util.misc.LoggedTunableNumber;
import java.util.Queue;
import java.util.function.DoubleSupplier;

/**
 * Module IO for a swerve module with two NEO Vortex motors, each on its own SparkFlex (one drive,
 * one turn), and a CTRE CANcoder measuring the module angle.
 *
 * <p>Drive velocity control runs on the Flex. Turn position control runs on the roboRIO using the
 * CANcoder angle, and the result is sent to the turn Flex as a voltage.
 */
public class ModuleIOFlex implements ModuleIO {
  private final Rotation2d zeroRotation;
  private final String moduleName;

  // Hardware
  private final SparkFlex driveSpark;
  private final SparkFlex turnSpark;
  private final RelativeEncoder driveEncoder;
  private final SparkClosedLoopController driveController;
  private final CANcoder cancoder;
  private final StatusSignal<Angle> cancoderPosition;
  private final StatusSignal<AngularVelocity> cancoderVelocity;

  // Turn control (on the roboRIO)
  private final PIDController turnPID = new PIDController(turnKp, turnKi, turnKd);
  private boolean turnClosedLoop = false;
  private Rotation2d turnSetpoint = Rotation2d.kZero;

  // Queue inputs from odometry thread
  private final Queue<Double> timestampQueue;
  private final Queue<Double> drivePositionQueue;
  private final Queue<Double> turnPositionQueue;

  // Connection debouncers
  private final Debouncer driveConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer turnConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  // Tunable gains (shared keys across all modules)
  private final LoggedTunableNumber driveKpTunable =
      new LoggedTunableNumber("Drive/Velocity/kP", driveKp);
  private final LoggedTunableNumber driveKdTunable =
      new LoggedTunableNumber("Drive/Velocity/kD", driveKd);
  private final LoggedTunableNumber turnKpTunable =
      new LoggedTunableNumber("Drive/Turn/kP", turnKp);
  private final LoggedTunableNumber turnKdTunable =
      new LoggedTunableNumber("Drive/Turn/kD", turnKd);

  public ModuleIOFlex(int module) {
    zeroRotation =
        switch (module) {
          case 0 -> frontLeftZeroRotation;
          case 1 -> frontRightZeroRotation;
          case 2 -> backLeftZeroRotation;
          case 3 -> backRightZeroRotation;
          default -> Rotation2d.kZero;
        };
    moduleName =
        switch (module) {
          case 0 -> "FL";
          case 1 -> "FR";
          case 2 -> "BL";
          case 3 -> "BR";
          default -> "M" + module;
        };
    driveSpark =
        new SparkFlex(
            switch (module) {
              case 0 -> frontLeftDriveCanId;
              case 1 -> frontRightDriveCanId;
              case 2 -> backLeftDriveCanId;
              case 3 -> backRightDriveCanId;
              default -> 0;
            },
            MotorType.kBrushless);
    turnSpark =
        new SparkFlex(
            switch (module) {
              case 0 -> frontLeftTurnCanId;
              case 1 -> frontRightTurnCanId;
              case 2 -> backLeftTurnCanId;
              case 3 -> backRightTurnCanId;
              default -> 0;
            },
            MotorType.kBrushless);
    cancoder =
        new CANcoder(
            switch (module) {
              case 0 -> frontLeftEncoderCanId;
              case 1 -> frontRightEncoderCanId;
              case 2 -> backLeftEncoderCanId;
              case 3 -> backRightEncoderCanId;
              default -> 0;
            });
    driveEncoder = driveSpark.getEncoder();
    driveController = driveSpark.getClosedLoopController();

    // Configure drive motor
    var driveConfig = new SparkFlexConfig();
    driveConfig
        .inverted(driveInverted)
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(driveMotorCurrentLimit)
        .voltageCompensation(12.0);
    driveConfig
        .encoder
        .positionConversionFactor(driveEncoderPositionFactor)
        .velocityConversionFactor(driveEncoderVelocityFactor)
        .uvwMeasurementPeriod(10)
        .uvwAverageDepth(2);
    driveConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(driveKp, driveKi, driveKd);
    driveConfig
        .signals
        .primaryEncoderPositionAlwaysOn(true)
        .primaryEncoderPositionPeriodMs((int) (1000.0 / odometryFrequency))
        .primaryEncoderVelocityAlwaysOn(true)
        .primaryEncoderVelocityPeriodMs(20)
        .appliedOutputPeriodMs(20)
        .busVoltagePeriodMs(20)
        .outputCurrentPeriodMs(20);
    tryUntilOk(
        driveSpark,
        5,
        () ->
            driveSpark.configure(
                driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
    tryUntilOk(driveSpark, 5, () -> driveEncoder.setPosition(0.0));

    // Configure turn motor (output only, the CANcoder provides position)
    var turnConfig = new SparkFlexConfig();
    turnConfig
        .inverted(turnInverted[module])
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(turnMotorCurrentLimit)
        .voltageCompensation(12.0);
    turnConfig
        .signals
        .appliedOutputPeriodMs(20)
        .busVoltagePeriodMs(20)
        .outputCurrentPeriodMs(20);
    tryUntilOk(
        turnSpark,
        5,
        () ->
            turnSpark.configure(
                turnConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

    // Configure CANcoder: report 0..1 rotations
    var encoderConfig = new CANcoderConfiguration();
    encoderConfig.MagnetSensor.SensorDirection =
        turnEncoderInverted[module]
            ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
    encoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 1.0;
    cancoder.getConfigurator().apply(encoderConfig);

    cancoderPosition = cancoder.getAbsolutePosition();
    cancoderVelocity = cancoder.getVelocity();
    cancoderPosition.setUpdateFrequency(odometryFrequency);
    cancoderVelocity.setUpdateFrequency(50.0);
    cancoder.optimizeBusUtilization();

    turnPID.enableContinuousInput(-Math.PI, Math.PI);

    // Create odometry queues
    timestampQueue = SparkOdometryThread.getInstance().makeTimestampQueue();
    drivePositionQueue =
        SparkOdometryThread.getInstance().registerSignal(driveSpark, driveEncoder::getPosition);
    var positionClone = cancoderPosition.clone(); // Status signals are not thread-safe
    turnPositionQueue =
        SparkOdometryThread.getInstance()
            .registerSignal(() -> positionClone.refresh().getValueAsDouble());
  }

  /** Module angle (zero-offset applied) from a raw CANcoder reading in rotations. */
  private Rotation2d toModuleAngle(double encoderRotations) {
    return Rotation2d.fromRotations(encoderRotations).minus(zeroRotation);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    // Drive inputs
    sparkStickyFault = false;
    ifOk(driveSpark, driveEncoder::getPosition, (value) -> inputs.drivePositionRad = value);
    ifOk(driveSpark, driveEncoder::getVelocity, (value) -> inputs.driveVelocityRadPerSec = value);
    ifOk(
        driveSpark,
        new DoubleSupplier[] {driveSpark::getAppliedOutput, driveSpark::getBusVoltage},
        (values) -> inputs.driveAppliedVolts = values[0] * values[1]);
    ifOk(driveSpark, driveSpark::getOutputCurrent, (value) -> inputs.driveCurrentAmps = value);
    inputs.driveConnected = driveConnectedDebounce.calculate(!sparkStickyFault);

    // Turn inputs: position/velocity from the CANcoder, effort from the Flex
    StatusCode encoderStatus = BaseStatusSignal.refreshAll(cancoderPosition, cancoderVelocity);
    inputs.turnPosition = toModuleAngle(cancoderPosition.getValueAsDouble());
    inputs.turnVelocityRadPerSec = Units.rotationsToRadians(cancoderVelocity.getValueAsDouble());

    sparkStickyFault = false;
    ifOk(
        turnSpark,
        new DoubleSupplier[] {turnSpark::getAppliedOutput, turnSpark::getBusVoltage},
        (values) -> inputs.turnAppliedVolts = values[0] * values[1]);
    ifOk(turnSpark, turnSpark::getOutputCurrent, (value) -> inputs.turnCurrentAmps = value);
    inputs.turnConnected =
        turnConnectedDebounce.calculate(!sparkStickyFault && encoderStatus.isOK());

    // Turn position loop on the roboRIO
    if (turnClosedLoop) {
      double volts =
          turnPID.calculate(inputs.turnPosition.getRadians(), turnSetpoint.getRadians());
      turnSpark.setVoltage(MathUtil.clamp(volts, -12.0, 12.0));
    } else {
      turnPID.reset();
    }

    // Allow per-module brake/coast selection from Elastic / SmartDashboard.
    SparkIdleModeTuner.syncIdleMode(
        driveSpark, "Drive/" + moduleName + "/DriveBrake", IdleMode.kCoast);
    SparkIdleModeTuner.syncIdleMode(
        turnSpark, "Drive/" + moduleName + "/TurnBrake", IdleMode.kBrake);

    // PID tuning from Elastic / SmartDashboard when in tuning mode.
    if (Constants.tuningMode) {
      LoggedTunableNumber.ifChanged(
          ("DrivePID_" + moduleName).hashCode(),
          values -> {
            SparkFlexConfig cfg = new SparkFlexConfig();
            cfg.closedLoop.pid(values[0], driveKi, values[1]);
            tryUntilOk(
                driveSpark,
                5,
                () ->
                    driveSpark.configure(
                        cfg, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
          },
          driveKpTunable,
          driveKdTunable);

      LoggedTunableNumber.ifChanged(
          ("TurnPID_" + moduleName).hashCode(),
          values -> turnPID.setPID(values[0], turnKi, values[1]),
          turnKpTunable,
          turnKdTunable);
    }

    // Odometry inputs
    inputs.odometryTimestamps =
        timestampQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryDrivePositionsRad =
        drivePositionQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryTurnPositions =
        turnPositionQueue.stream().map(this::toModuleAngle).toArray(Rotation2d[]::new);
    timestampQueue.clear();
    drivePositionQueue.clear();
    turnPositionQueue.clear();
  }

  @Override
  public void setDriveOpenLoop(double output) {
    driveSpark.setVoltage(output);
  }

  @Override
  public void setTurnOpenLoop(double output) {
    turnClosedLoop = false;
    turnSpark.setVoltage(output);
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    double ffVolts = driveKs * Math.signum(velocityRadPerSec) + driveKv * velocityRadPerSec;
    driveController.setSetpoint(
        velocityRadPerSec,
        ControlType.kVelocity,
        ClosedLoopSlot.kSlot0,
        ffVolts,
        ArbFFUnits.kVoltage);
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    turnClosedLoop = true;
    turnSetpoint = rotation;
  }
}
