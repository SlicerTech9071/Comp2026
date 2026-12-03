package frc.robot.commands;

import java.util.function.BooleanSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.HopperSubsystem;

public class ExpandTest extends Command{
    HopperSubsystem hopper;
    BooleanSupplier foward;
    public ExpandTest(HopperSubsystem hopper,BooleanSupplier foward) {
        this.hopper = hopper;
        this.foward = foward;
        addRequirements(hopper);
    }

    @Override
    public void initialize() {}

    @Override
    public void execute() {
        hopper.runExpansionMotors(foward.getAsBoolean());
    }

    @Override
    public void end(boolean interrupted) {
        hopper.stopExpansion();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
