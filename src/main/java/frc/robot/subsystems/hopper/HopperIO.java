package frc.robot.subsystems.hopper;

public interface HopperIO {
    

// Run the Hopper Motor //

default void motor_run(double volts) {}



// Stop the Motor //
default void motor_stop() {}


default void updateInputs(HopperIOInputsAutoLogged inputs) {}

}