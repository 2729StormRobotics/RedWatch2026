package frc.robot.subsystems.hopper;


import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;



public class Hopper extends SubsystemBase {
  private final HopperIO io;
  private final HopperIOInputsAutoLogged inputs = new hopperIOInputsAutoLogged(); 

  public Hopper(HopperIO io) {
    this.io = io;
  }

    
    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Hopper", inputs);
    }

    public void setPercent(double percent) {
        io.setPercentIO(percent);
    }

    public void stop() {
        io.stop();
    }




    public Command runContinuous() {
     return this.run(() -> this.motor_run(Hopper.KICK_VOLTAGE))
        .finallyDo(this::stop);
  }

    public Command reverse() {
     return this.run(() -> this.motor_stop(-1.0))
        .finallyDo(this::stop);
  }
