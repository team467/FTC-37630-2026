package org.firstinspires.ftc.teamcode.mechanisms.intake;

import com.seattlesolvers.solverslib.command.CommandBase;

public class IntakeRunCommand extends CommandBase {

    private final Intake intake;

    public IntakeRunCommand(Intake intake) {
        this.intake = intake;
        addRequirements(intake);
    }

    @Override
    public void initialize() {
        intake.start();
    }

    @Override
    public void end(boolean interrupted) {
        intake.stop();
    }
}
