package frc.robot.commands;

import org.wpilib.command2.Command;
import org.wpilib.system.Timer;

import frc.robot.subsystems.Intake2026;

public class WiggleIntakeCommand extends Command {
    private final Intake2026 intake;
    private double lastKnownTime;

    public WiggleIntakeCommand(Intake2026 intake) {
        this.intake = intake;
        addRequirements(intake);
    }

    @Override
    public void initialize() {
        intake.runForwards();
        intake.moveElbowUp();
        lastKnownTime = Timer.getTimestamp();
    }

    @Override
    public void execute() {
        double currentTime = Timer.getTimestamp();
        if (intake.isAtLowerLimit()) {
            intake.moveElbowUp();
            lastKnownTime = currentTime;
            // No longer brings intake all the way up, just makes it not "Down", better for new
            // hopper
        } else if (!intake.isAtLowerLimit() || currentTime > lastKnownTime + 0.5) {
            intake.moveElbowDown();
            lastKnownTime = currentTime;
        }
    }

    @Override
    public void end(boolean interrupted) {
        intake.moveElbowDown();
        intake.stop();
    }
}
