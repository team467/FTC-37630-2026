package org.firstinspires.ftc.teamcode.autos;

import static org.firstinspires.ftc.teamcode.autos.AutosConstants.AIM_TOLERANCE_DEGREES;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.EMPTY_ROBOT_MS;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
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
    private Follower follower;
    private Turret turret;
    private Shooter shooter;
    private Cell cell;

    protected abstract boolean isRed();
    protected abstract Pose startPose();
    protected abstract Path shootPath();
    protected abstract Path parkPath();

    @Override
    public void initialize() {
        cell = isRed() ? Cell.AUDIENCE_SIDE_RED : Cell.SCORING_SIDE_BLUE;
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose());

        Intake intake = new Intake(hardwareMap, telemetry);
        Indexer indexer = new Indexer(hardwareMap, telemetry);
        turret = new Turret();
        turret.init(hardwareMap);
        shooter = new Shooter(hardwareMap, telemetry);

        new Trigger(this::canShoot)
                .whenActive(indexer.forward())
                .whenInactive(indexer.stop());

        schedule(
                new ParallelDeadlineGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, shootPath()),
                                new WaitCommand(EMPTY_ROBOT_MS),
                                new FollowPathCommand(follower, parkPath())
                        ),
                        intake.intake(),
                        turret.moveToAngle(this::getCellAngle),
                        shooter.shootToHive(this::getCellDistance)
                ),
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

    private double getCellAngle() {
        Pose robot = follower.pose();
        return turret.autoAim(robot.x(), robot.y(), robot.heading(), cell.x(), cell.y());
    }

    private double getCellDistance() {
        Pose robot = follower.pose();
        return Math.hypot(cell.x() - robot.x(), cell.y() - robot.y());
    }

    private boolean canShoot() {
        return shooter.isAtTargetVelocity()
                && turret.isAtTarget(AIM_TOLERANCE_DEGREES)
                && cell.canSee(follower.pose());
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
        telemetry.addData("Aimed", turret.isAtTarget(AIM_TOLERANCE_DEGREES));
        telemetry.addData("Can Shoot", canShoot());
        telemetry.update();
    }
}
