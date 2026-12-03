public class HopperIOReal {
    
    hopper_motor = new SparkFlex(HopperConstants.MOTOR_ID, MotorType.kBrushless);


    SparkMaxConfig config = new SparkMaxConfig();
    config
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(kickerConstants.CURRENT_LIMIT_AMPS)
        .inverted(kickerConstants.MOTOR_INVERTED)
        .voltageCompensation(12.0);
    

    tryUntilOk(motor, 5, () -> 
        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));



        

    default void motor_run(double volts){

        motor.set(volts);

    }

    
    default void motor_stop(){

        motor.stop();
    }

















    }


