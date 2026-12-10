
package frc.robot.subsystems.hopper;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Hopper extends SubsystemBase {

    private final HopperIO io;
    private final HopperIOInputsAutoLogged inputs =
        new HopperIOInputsAutoLogged();

    private static final double KICK_VOLTAGE = 6.0;

    public Hopper(HopperIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Hopper", inputs);
    }

    public void setPercent(double percent) {
        io.motor_run(percent);
    }

    public void motor_stop() {
        io.motor_stop();
    }

    public Command runContinuous() {
        return this.run(() -> setPercent(KICK_VOLTAGE / 12.0))
            .finallyDo(this::motor_stop);
    }

    public Command reverse() {
        return this.run(() -> setPercent(-1.0))
            .finallyDo(this::motor_stop);
    }
}
