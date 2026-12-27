package org.firstinspires.ftc.teamcode.mechanisms.drive;

import com.seattlesolvers.solverslib.command.CommandBase;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import java.util.function.Supplier;

public class Driving extends CommandBase {
    private final Drive drive;
    private final Supplier<Double> forwardSupplier;
    private final Supplier<Double> strafeSupplier;
    private final Supplier<Double> rotateSupplier;

    public Driving(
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
    public void initialize() {
        drive.init(hardwareMap, telemetry);
        // drive.setPose(DriveConstants.initX, DriveConstants.initY, DriveConstants.initAng);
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
