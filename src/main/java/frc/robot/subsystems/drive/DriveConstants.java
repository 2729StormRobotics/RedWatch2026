// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;

/**
 * Constants for the test chassis: rectangular frame, four swerve modules, each with TWO NEO Vortex
 * motors (one drive, one turn), each on its own SparkFlex.
 *
 * <p>Every value marked TODO is a placeholder until the mechanical team gives us real numbers.
 */
public final class DriveConstants {

  // ═══════════════════════════════════════════════════════════════════════════
  // CHASSIS DIMENSIONS (RECTANGULAR) - TODO: replace with measured values
  // ═══════════════════════════════════════════════════════════════════════════

  /** Full frame length (front-to-back), including bumpers if you want them counted. */
  public static final double frameLengthMeters = Units.inchesToMeters(30.0); // TODO

  /** Full frame width (left-to-right). */
  public static final double frameWidthMeters = Units.inchesToMeters(26.0); // TODO

  /**
   * Distance between left and 
   * right wheel centers (the Y axis). Measure between module wheel
   * contact centers, NOT the frame edges.
   */
  public static final double trackWidth = Units.inchesToMeters(16.5); // TODO

  /** Distance between front and back wheel centers (the X axis). */
  public static final double wheelBase = Units.inchesToMeters(34 + 5/8); // TODO

  /** Distance from robot center to a module (used for max angular speed). */
  public static final double driveBaseRadius = Math.hypot(trackWidth / 2.0, wheelBase / 2.0);

  /** Module order everywhere in the code: FL, FR, BL, BR. +X is forward, +Y is left. */
  public static final Translation2d[] moduleTranslations =
      new Translation2d[] {
        new Translation2d(wheelBase / 2.0, trackWidth / 2.0), // Front Left
        new Translation2d(wheelBase / 2.0, -trackWidth / 2.0), // Front Right
        new Translation2d(-wheelBase / 2.0, trackWidth / 2.0), // Back Left
        new Translation2d(-wheelBase / 2.0, -trackWidth / 2.0) // Back Right
      };

  // ═══════════════════════════════════════════════════════════════════════════
  // WHEEL & GEARING - TODO: replace with the module's real numbers
  // ═══════════════════════════════════════════════════════════════════════════

  /** Measure the real wheel, tread wears down. */
  public static final double wheelDiameterMeters = Units.inchesToMeters(3.0); // TODO

  public static final double wheelRadiusMeters = wheelDiameterMeters / 2.0;
  public static final double wheelCircumferenceMeters = wheelDiameterMeters * Math.PI;

  /** Drive motor rotations per wheel rotation (e.g. 6.75 means 6.75:1). */
  public static final double driveMotorReduction = 6.75; // TODO

  /** Turn motor rotations per module (azimuth) rotation. Only used in sim. */
  public static final double turnMotorReduction = 150.0 / 7.0; // TODO

  // ═══════════════════════════════════════════════════════════════════════════
  // SPEED LIMITS
  // ═══════════════════════════════════════════════════════════════════════════

  /** Max free speed of a Vortex in RPM. */
  public static final double vortexFreeSpeedRpm = 6784.0;

  /** Theoretical wheel free speed (m/s) from gearing and wheel size. */
  public static final double theoreticalMaxSpeedMetersPerSec =
      (vortexFreeSpeedRpm / 60.0 / driveMotorReduction) * wheelCircumferenceMeters;

  /** Speed we actually allow. 90% of theoretical leaves headroom for the controller. */
  public static final double maxSpeedMetersPerSec = 0.9 * theoreticalMaxSpeedMetersPerSec;

  public static final double maxAccelerationMetersPerSecSq = 4.5; // TODO tune

  // ═══════════════════════════════════════════════════════════════════════════
  // ODOMETRY THREAD
  // ═══════════════════════════════════════════════════════════════════════════
  public static final double odometryFrequency = 100.0; // Hz

  // ═══════════════════════════════════════════════════════════════════════════
  // CAN IDs - TODO: match the real wiring
  // ═══════════════════════════════════════════════════════════════════════════

  // Drive Vortex on SparkFlex
  public static final int frontLeftDriveCanId = 11; 
  public static final int frontRightDriveCanId = 21; 
  public static final int backLeftDriveCanId = 31; 
  public static final int backRightDriveCanId = 41;

  // Turn Vortex on SparkFlex
  public static final int frontLeftTurnCanId = 10;
  public static final int frontRightTurnCanId = 20;
  public static final int backLeftTurnCanId = 30;
  public static final int backRightTurnCanId = 40;

  // CTRE through-bore encoders (CANcoders), one per module, on the module's output shaft
  public static final int frontLeftEncoderCanId = 4;
  public static final int frontRightEncoderCanId = 2;
  public static final int backLeftEncoderCanId = 3;
  public static final int backRightEncoderCanId = 1;

  // ═══════════════════════════════════════════════════════════════════════════
  // MODULE ZERO ROTATIONS (absolute encoder offsets) - TODO: calibrate
  // ═══════════════════════════════════════════════════════════════════════════
  // 1. Point all wheels straight forward (bevel gears the same way)
  // 2. Read each module's absolute encoder position (radians) from the log
  // 3. Enter those values here
  public static final Rotation2d frontLeftZeroRotation = Rotation2d.fromRotations(-0.25 + 0.42236328125000006);
  public static final Rotation2d frontRightZeroRotation = Rotation2d.fromRotations(0.053564453124999856-.25);
  public static final Rotation2d backLeftZeroRotation = Rotation2d.fromRotations(0.45402560763888883 -.25 + 0.5);
  public static final Rotation2d backRightZeroRotation = Rotation2d.fromRotations(0.2905273437);

  // ═══════════════════════════════════════════════════════════════════════════
  // DRIVE MOTOR (NEO Vortex)
  // ═══════════════════════════════════════════════════════════════════════════
  public static final DCMotor driveGearbox = DCMotor.getNeoVortex(1);
  public static final int driveMotorCurrentLimit = 60; // Amps
  public static final boolean driveInverted = false; // TODO flip if wheels drive backwards

  // Encoder conversion factors (motor rotations -> wheel radians)
  public static final double driveEncoderPositionFactor =
      (2.0 * Math.PI) / driveMotorReduction; // rad per motor rotation
  public static final double driveEncoderVelocityFactor =
      (2.0 * Math.PI) / 60.0 / driveMotorReduction; // rad/s per motor RPM

  // Velocity PID (on-controller). Feedforward does most of the work.
  public static final double driveKp = 0.005; // TODO tune
  public static final double driveKi = 0.0;
  public static final double driveKd = 0.0;

  // Feedforward: volts = kS * sign(v) + kV * v   (v in wheel rad/s)
  // kV default is 12 V / theoretical free wheel speed (rad/s). Characterize to refine.
  public static final double driveKs = 0.1; // TODO characterize
  public static final double driveKv = 
      12.0 / (vortexFreeSpeedRpm * 2.0 * Math.PI / 60.0 / driveMotorReduction);

  // Simulation values
  public static final double driveSimP = 0.0;
  public static final double driveSimD = 0.0;
  public static final double driveSimKs = 0.0;
  public static final double driveSimKv = driveKv;

  // ═══════════════════════════════════════════════════════════════════════════
  // TURN MOTOR (NEO Vortex)
  // ═══════════════════════════════════════════════════════════════════════════
  public static final DCMotor turnGearbox = DCMotor.getNeoVortex(1);
  public static final int turnMotorCurrentLimit = 40; // Amps
  public static final boolean[] turnInverted = {true, true, true, true}; // TODO

  // CANcoder (absolute). Flip if the module turns the wrong way / oscillates when it moves.
  public static final boolean[] turnEncoderInverted = {false, false, false, false}; // TODO

  // Turn PID runs on the roboRIO (the CANcoder can't feed the Flex directly).
  // Output is VOLTS per radian of error.
  public static final double turnKp = 1; // TODO tune
  public static final double turnKi = 0.0;
  public static final double turnKd = 0.000;

  // Simulation values
  public static final double turnSimP = 8.0;
  public static final double turnSimD = 0.0;

  // ═══════════════════════════════════════════════════════════════════════════
  // PATHPLANNER
  // ═══════════════════════════════════════════════════════════════════════════
  public static final double robotMassKg = Units.lbsToKilograms(40.0); // TODO weigh it

  /** Rough rectangular-slab estimate: m * (L^2 + W^2) / 12. Replace with CAD value if available. */
  public static final double robotMOI =
      robotMassKg
          * (frameLengthMeters * frameLengthMeters + frameWidthMeters * frameWidthMeters)
          / 12.0;

  public static final double wheelCOF = 1.2; // TODO tread dependent

  public static final RobotConfig ppConfig =
      new RobotConfig(
          robotMassKg,
          robotMOI,
          new ModuleConfig(
              wheelRadiusMeters,
              maxSpeedMetersPerSec,
              wheelCOF,
              driveGearbox.withReduction(driveMotorReduction),
              driveMotorCurrentLimit,
              1),
          moduleTranslations);

  private DriveConstants() {}
}
