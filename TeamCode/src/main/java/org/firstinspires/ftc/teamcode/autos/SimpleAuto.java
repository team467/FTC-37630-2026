package org.firstinspires.ftc.teamcode.autos;

import static org.firstinspires.ftc.teamcode.autos.AutosConstants.AIM_TOLERANCE_DEGREES;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public abstract class SimpleAuto extends CommandOpMode {
    private static final double SHOOT_RPM = 3000;
    private static final double RPM_TOLERANCE = 300;

    private static final byte RED_CELL = 1;
    private static final double RED_CELL_X = 57.5;
    private static final double RED_CELL_Y = 51.3;
    private static final byte BLUE_CELL = 4;
    private static final double BLUE_CELL_X = 84.0;
    private static final double BLUE_CELL_Y = 90.2;

    private Follower follower;
    private Intake intake;
    private Indexer indexer;
    private Turret turret;
    private Shooter shooter;
    private Pose shootPose;
    private boolean shooting = false;
    private boolean parking = false;

    protected abstract boolean isRed();
    protected abstract Pose startPose();
    protected abstract Path shootPath();
    protected abstract Path parkPath();

    @Override
    public void initialize() {
        follower = Constants.create(hardwareMap);
        shootPose = shootPath().endPose();
        intake = new Intake(hardwareMap, telemetry);
        indexer = new Indexer(hardwareMap, telemetry);
        turret = new Turret();
        shooter = new Shooter(hardwareMap, telemetry);
        turret.init(hardwareMap);

        new Trigger(this::canShoot)
            .whenActive(indexer.forward())
            .whenInactive(indexer.stop());

        schedule(
            new SequentialCommandGroup(
                new FollowPathCommand(follower, shootPath()),
                new InstantCommand(() -> shooting = true),
                new WaitCommand(4 * AutosConstants.SHOOT_MS),
                new InstantCommand(() -> {
                    shooting = false;
                    parking = true;
                }),
                new FollowPathCommand(follower, parkPath())
            ),
            new RunCommand(this::aimAndSpinUp, turret),
            new RunCommand(this::showTelemetry)
        );
    }

    @Override
    public void initialize_loop() {
        follower.setPose(startPose());
    }

    @Override
    public void run() {
        follower.update();
        super.run();
    }

    private void aimAndSpinUp() {
        // keep the turret still while parking
        Pose robot = parking ? shootPose : follower.pose();
        double cellX = isRed() ? RED_CELL_X : BLUE_CELL_X;
        double cellY = isRed() ? RED_CELL_Y : BLUE_CELL_Y;
        turret.moveToAngle(turret.autoAim(robot.x(), robot.y(), robot.heading(), cellX, cellY));
        turret.shootAtRPM(SHOOT_RPM);
    }

    private boolean atSpeed() {
        return Math.abs(Math.abs(turret.getRPM()) - SHOOT_RPM) <= RPM_TOLERANCE;
    }

    private boolean canShoot() {
        Pose robot = follower.pose();
        return shooting
                && atSpeed()
                && turret.isAtTarget(AIM_TOLERANCE_DEGREES)
                && turret.canSee(isRed() ? RED_CELL : BLUE_CELL,
                        robot.x(), robot.y(), robot.heading());
    }

    protected static Interpolator turnWhileParking(Pose from, Pose to) {
        return Interpolator.piecewise()
            .until(0.15, Interpolator.constant(from))
            .until(0.80, Interpolator.linear(from, to))
            .until(1, Interpolator.constant(to));
    }

    private void showTelemetry() {
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Shooter RPM", turret.getRPM());
        telemetry.addData("Aimed", turret.isAtTarget(AIM_TOLERANCE_DEGREES));
        telemetry.addData("Can Shoot", canShoot());
        telemetry.update();
    }
}
