package frc.robot.util.drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants;
import java.util.function.DoubleSupplier;

/** Driver input mapping: two joysticks (translator + rotator). */
public class DriveControls {
  /** Translator joystick for forward/strafe movement. */
  public static final CommandJoystick m_translator =
      new CommandJoystick(Constants.ElectricalLayout.CONTROLLER_DRIVER_ID);

  /** Rotator joystick for rotation control. */
  public static final CommandJoystick m_rotator =
      new CommandJoystick(Constants.ElectricalLayout.CONTROLLER_OPERATOR_ID);

  /** Forward/backward drive input (-1..1). */
  public static DoubleSupplier DRIVE_FORWARD;

  /** Left/right strafe drive input (-1..1). */
  public static DoubleSupplier DRIVE_STRAFE;

  /** Rotation drive input (-1..1). */
  public static DoubleSupplier DRIVE_ROTATE;

  /** Resets the gyro heading. */
  public static Trigger RESET_GYRO;

  private static double deadband(double value) {
    return MathUtil.applyDeadband(value, Constants.OperatorConstants.kDriveDeadband);
  }

  /** Call once during robot initialization. */
  public static void configureControls() {
    DRIVE_FORWARD = () -> deadband(-m_translator.getY() * 0.8);
    DRIVE_STRAFE = () -> deadband(-m_translator.getX() * 0.8);
    DRIVE_ROTATE = () -> deadband(-m_rotator.getHID().getRawAxis(3) / 2);

    RESET_GYRO = m_translator.button(12);
  }
}
