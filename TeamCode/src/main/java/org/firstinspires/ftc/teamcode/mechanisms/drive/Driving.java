package org.firstinspires.ftc.teamcode.mechanisms.drive;

import com.seattlesolvers.solverslib.command.CommandBase;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.function.Supplier;

public class Driving extends CommandBase {
    private final Drive drive;
    public final HardwareMap hardwareMap;
    private final Supplier<Double> forwardSupplier;
    private final Supplier<Double> strafeSupplier;
    private final Supplier<Double> rotateSupplier;
    private final double x;
    private final double y;
    private final double ang;

    public Driving(
        Drive drive,
        HardwareMap hardwareMap,
        Supplier<Double> forwardSupplier,
        Supplier<Double> strafeSupplier,
        Supplier<Double> rotateSupplier,
        double initX,
        double initY,
        double initHeadingRad
    ) {
        this.drive = drive;
        this.hardwareMap = hardwareMap;
        this.forwardSupplier = forwardSupplier;
        this.strafeSupplier = strafeSupplier;
        this.rotateSupplier = rotateSupplier;
        this.x = initX;
        this.y = initY;
        this.ang = initHeadingRad;
        addRequirements(drive);
    }

    @Override
    public void initialize() {
        drive.init(hardwareMap);
        drive.setDrivePID();
        drive.setPose(x, y, ang);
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
