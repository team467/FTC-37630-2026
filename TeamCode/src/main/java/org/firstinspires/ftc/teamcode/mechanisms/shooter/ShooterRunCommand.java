package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import com.seattlesolvers.solverslib.command.CommandBase;

public class ShooterRunCommand extends CommandBase {

    private final Shooter shooter;
    private final double rpm;

    public ShooterRunCommand(Shooter shooter, double rpm) {
        this.shooter = shooter;
        this.rpm = rpm;
        addRequirements(shooter);
    }

    @Override
    public void initialize() {
        shooter.shootAtRPM(rpm);
    }

    @Override
    public void end(boolean interrupted) {
        shooter.stop();
    }
}
