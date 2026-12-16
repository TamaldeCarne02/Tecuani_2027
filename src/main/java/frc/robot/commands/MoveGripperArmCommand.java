package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.GripperArm;

public class MoveGripperArmCommand extends Command {
     private final GripperArm gripperArm;

    public MoveGripperArmCommand(GripperArm gripperArm) {
        this.gripperArm = gripperArm;
        addRequirements(gripperArm);
    }

    @Override
    public void execute() {
        gripperArm.setpoint();
    }

    @Override
    public boolean isFinished() {
        return gripperArm.armcontroller.atSetpoint();
    }

    @Override
    public void end(boolean interrupted) {
        gripperArm.stop();
    }
    
}
