package frc.robot.subsystems.hopper;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import com.revrobotics.REVLibError;
import com.revrobotics.spark.SparkBase;
import java.util.function.Supplier;

import frc.robot.subsystems.kicker.kickerIO.kickerIOInputs;
import frc.robot.util.SparkIdleModeTuner;

public class HopperIOReal implements HopperIO{
    private final SparkFlex motor;
    private final RelativeEncoder encoder;

public HopperIOReal() {
    encoder = null;
    motor = new SparkFlex(HopperConstants.MOTOR_ID, MotorType.kBrushless);


    SparkMaxConfig config = new SparkMaxConfig();
    config
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(HopperConstants.CURRENT_LIMIT_AMPS)
        .inverted(HopperConstants.MOTOR_INVERTED)
        .voltageCompensation(12.0);
    

    tryUntilOk(motor, 5, () -> 
        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)
        );
    }
    


        
@Override
    public void motor_run(double volts){

        motor.set(volts);

    }

@Override
    public void motor_stop(){

        motor.stopMotor();
    }






    private static void tryUntilOk(SparkBase spark, int maxAttempts, Supplier<REVLibError> command) {
        for (int i = 0; i < maxAttempts; i++) {
          if (command.get() == REVLibError.kOk) break;
        }
      }










    }


