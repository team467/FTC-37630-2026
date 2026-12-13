package org.firstinspires.ftc.teamcode.mechanisms.drive.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;

import java.util.function.Supplier;

public class DriveFieldRelativeCommand extends CommandBase {

    private final Drive drive;
    private final Supplier<Double> forwardSupplier;
    private final Supplier<Double> strafeSupplier;
    private final Supplier<Double> rotateSupplier;

    public DriveFieldRelativeCommand(
            Drive drive,
            Supplier<Double> forwardSupplier,
            Supplier<Double> strafeSupplier,
            Supplier<Double> rotateSupplier
    ) {
        this.drive = drive;
        this.forwardSupplier = forwardSupplier;
        this.strafeSupplier = strafeSupplier;
        this.rotateSupplier = rotateSupplier;
        addRequirements(drive);
    }

    @Override
    public void execute() {
        drive.driveFieldRelative(
                forwardSupplier.get(),
                strafeSupplier.get(),
                rotateSupplier.get()
        );
    }

    @Override
    public void end(boolean interrupted) {
        drive.stop();
    }
}
