package org.firstinspires.ftc.teamcode.autos;

import static org.firstinspires.ftc.teamcode.autos.AutosConstants.AIM_TOLERANCE_DEGREES;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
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

    protected abstract boolean isRed();
    protected abstract Pose startPose();
    protected abstract Path shootPath();
    protected abstract Path parkPath();

    @Override
    public void initialize() {
        follower = Constants.create(hardwareMap);
        Intake intake = new Intake(hardwareMap, telemetry);
        Indexer indexer = new Indexer(hardwareMap, telemetry);
        turret = new Turret();
        shooter = new Shooter(hardwareMap, telemetry);
        turret.init(hardwareMap);

        new Trigger(this::canShoot)
                .whenActive(indexer.forward())
                .whenInactive(indexer.stop());

        schedule(new ParallelDeadlineGroup(
                new SequentialCommandGroup(
                        new ParallelCommandGroup(
                                new SequentialCommandGroup(
                                        new FollowPathCommand(follower, shootPath()),
                                        new WaitCommand(4 * AutosConstants.SHOOT_MS)
                                ),
                                turret.shoot(
                                        () -> (follower.pose().x()),
                                        () -> (follower.pose().y()),
                                        () -> isRed() ? Cell.AUDIENCE_SIDE_RED.x() : Cell.SCORING_SIDE_BLUE.x(),
                                        () -> isRed() ? Cell.AUDIENCE_SIDE_RED.y() : Cell.SCORING_SIDE_BLUE.y()
                                )
                        ),
                        new FollowPathCommand(follower, parkPath())
                ),
                intake.intake(),
                new RunCommand(this::showTelemetry)
        ));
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

    private boolean canShoot() {
        if (!turret.isAtTarget(AIM_TOLERANCE_DEGREES)) { return false; }
        if (!shooter.isAtTargetVelocity()) { return false; }
        Pose robot = follower.pose();
        double x = robot.x() + 3.137269 * Math.cos(robot.heading());
        double y = robot.y() + 3.137269 * Math.sin(robot.heading());
        if (!isRed()) { y = 141.5 - y; x = 141.5 - x; }
        if (x < 49.2) { return (y <= ((23 * x)/191) + (double) (16695/382)); }
        else if (x <= 66.4) { return (y <= 49.4); }
        else { return (y <= ((-23 * x)/(191)) + (double) (110063 / 1910)); }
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
        telemetry.addData("Shooter RPM", shooter.getRPM());
        telemetry.addData("Aimed", turret.isAtTarget(AIM_TOLERANCE_DEGREES));
        telemetry.addData("Can Shoot", canShoot());
        telemetry.update();
    }
}
