package frc.robot.subsystems.drive;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import frc.robot.Constants.GripperConstants;

public class Gripper {
    public final SparkMax gripperMotor = new SparkMax(GripperConstants.GripperID,GripperConstants.GripperType);

    private final SparkMaxConfig gripperConfig = new SparkMaxConfig();

    public Gripper(){
        gripperConfig
        .idleMode(IdleMode.kBrake)
        .inverted(false);
    }


    
    public void run(double velocity){
        gripperMotor.set(velocity);

    }

}
