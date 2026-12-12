package org.firstinspires.ftc.teamcode.mechanisms.drive.commands;

import static org.firstinspires.ftc.teamcode.mechanisms.drive.DriveConstants.TURN_POWER;
import static org.firstinspires.ftc.teamcode.mechanisms.drive.DriveConstants.TURN_TOLERANCE_DEGREES;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;

public class TurnToCommand extends CommandBase {

    private final Drive drive;
    private final double targetHeadingDegrees;
    private final double toleranceDegrees;

    public TurnToCommand(Drive drive, double targetHeadingDegrees) {
        this(drive, targetHeadingDegrees, TURN_TOLERANCE_DEGREES);
    }

    public TurnToCommand(Drive drive, double targetHeadingDegrees, double toleranceDegrees) {
        this.drive = drive;
        this.targetHeadingDegrees = targetHeadingDegrees;
        this.toleranceDegrees = toleranceDegrees;
        addRequirements(drive);
    }

    @Override
    public void execute() {
        double error = wrapAngle(targetHeadingDegrees - drive.getHeadingDegrees());
        double direction = error >= 0 ? 1.0 : -1.0;
        drive.driveFieldRelative(0.0, 0.0, direction * TURN_POWER);
    }

    @Override
    public boolean isFinished() {
        return Math.abs(wrapAngle(targetHeadingDegrees - drive.getHeadingDegrees())) <= toleranceDegrees;
    }

    @Override
    public void end(boolean interrupted) {
        drive.stop();
    }

    private static double wrapAngle(double degrees) {
        return ((degrees % 360.0) + 540.0) % 360.0 - 180.0;
    }
}
