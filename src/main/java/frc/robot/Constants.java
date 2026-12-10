// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/** Robot-wide constants. Drivetrain constants live in {@code DriveConstants}. */
public final class Constants {

  /** Mode to use when running in simulation (REAL is treated as SIM there). */
  public static final Mode mode = Mode.REAL;

  /** Current robot mode (determined from the runtime environment). */
  public static final Mode currentMode = getRobotMode();

  /** Enables on-dashboard PID tuning. */
  public static final boolean tuningMode = true;

  /** Set by tools that run without a HAL (e.g. unit tests). */
  public static boolean disableHAL = false;

  public static void disableHAL() {
    disableHAL = true;
  }

  public enum Mode {
    /** Running on a real robot. */
    REAL,
    /** Running a physics simulator. */
    SIM,
    /** Replaying from a log file. */
    REPLAY
  }

  public static Mode getRobotMode() {
    if (RobotBase.isReal()) {
      return Mode.REAL;
    }
    return mode == Mode.REPLAY ? Mode.REPLAY : Mode.SIM;
  }

  /** Operator input settings. */
  public static final class OperatorConstants {
    /** Deadband for joystick inputs to prevent drift. */
    public static final double kDriveDeadband = 0.025;
  }

  /** USB ports. */
  public static final class ElectricalLayout {
    /** Translator joystick (forward/strafe). */
    public static final int CONTROLLER_DRIVER_ID = 2;

    /** Rotator joystick (twist). */
    public static final int CONTROLLER_OPERATOR_ID = 1;
  }
}
