package org.firstinspires.ftc.teamcode.autos;

import java.util.function.BooleanSupplier;
import java.util.function.Function;
import java.util.function.Supplier;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.CommandOpMode;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;

import com.pedropathing.follower.Follower;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;

public class AutonomousOpModeTemplate extends CommandOpMode {
    private Follower follower;
    private Drive drive;
    private Intake intake;
    private Indexer indexer;
    private Shooter shooter;
    private Turret turret;

    protected Pose startPose;
    protected Function<Follower, SequentialCommandGroup> route;
    protected BooleanSupplier canShoot;

    private Supplier<Byte> targetCellSupplier;
    private Supplier<Double> targetXSupplier;
    private Supplier<Double> targetYSupplier;
    private byte targetCell;
    private double targetX;
    private double targetY;

    protected Command aim(byte cell) { return new InstantCommand(() -> targetCell = cell); }

    private Command updateTarget() { return new RunCommand(() -> {
        targetX = 57.5;
        targetY = 51.3;
        if (targetCellSupplier.get() == 2) { targetY = 141.5 - targetY; }
        else if (targetCellSupplier.get() == 3) { targetX = 141.5 - targetX; }
        else if (targetCellSupplier.get() == 4) {
            targetY = 141.5 - targetY;
            targetX = 141.5 - targetX;
        }
    }); }

    @Override
    public void initialize() {
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        drive = new Drive();
        intake = new Intake(hardwareMap, telemetry);
        indexer = new Indexer(hardwareMap, telemetry);
        turret = new Turret();
        shooter = new Shooter(hardwareMap, telemetry);

        canShoot = () -> turret.canSee(targetCellSupplier.get(), drive);
        targetXSupplier = () -> (targetX);
        targetYSupplier = () -> (targetY);
        targetCellSupplier = () -> (targetCell);

        schedule(new SequentialCommandGroup(
            new InstantCommand(turret::init, turret),
            new ParallelDeadlineGroup(
                new WaitCommand(30000),
                route.apply(follower),
                new ConditionalCommand(
                    indexer.forward(), indexer.stop(),
                    () -> shooter.isAtTargetVelocity() && canShoot.getAsBoolean()
                ),
                intake.startMotor(),
                intake.startServos(),
                updateTarget(),
                turret.shoot(
                    drive.getPose().getX(),
                    drive.getPose().getY(),
                    drive.getHeadingRadians(),
                    targetXSupplier, targetYSupplier
                ),
                new RunCommand(telemetry::update)
            ),
            new ParallelCommandGroup(indexer.stop(), intake.stopMotor(), intake.stopServos())
        ));
    }

    @Override
    public void run() { follower.update(); super.run(); }
}