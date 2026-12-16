package frc.robot.subsystems.drive;

import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.GripperConstants;

public class GripperArm extends SubsystemBase {
    private final SparkMax GripperArmMotor = new SparkMax(GripperConstants.GripperArmID, GripperConstants.GripperArmType);
    public final SparkMaxConfig GripperArmMotorConfig = new SparkMaxConfig();
    public final SparkAbsoluteEncoder gripperArmAbsoluteEncoder = GripperArmMotor.getAbsoluteEncoder();

    public PIDController armcontroller = new PIDController(0.5,0,0);
    private double setpointRad = 0.0;


   public GripperArm(){
        GripperArmMotorConfig
        .inverted(false)
        .idleMode(IdleMode.kBrake);

        armcontroller.setTolerance(0.05,1);
    }  

    public void setpoint(){
        double error = armcontroller.calculate(gripperArmAbsoluteEncoder.getPosition(),
        GripperConstants.setpoint);

        GripperArmMotor.set(error);
    }



    public void run(double velocity){
        GripperArmMotor.set(velocity);
    }



    public double getposition(){
        return gripperArmAbsoluteEncoder.getPosition();
    }
    
    public void stop(){
        GripperArmMotor.set(0);
    }   
}
