package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.TARGET_RPM;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;
import org.firstinspires.ftc.teamcode.pedro_pathing.Pedro_Constants;

@Autonomous(name = "Auto5 - Red 4 Tip")
public class Auto5 extends CommandOpMode {

    private Follower follower;
    private Intake intake;
    private Indexer indexer;
    private Shooter shooter;

    // Runs when you press INIT
    @Override
    public void initialize() {
        follower = Pedro_Constants.create(hardwareMap);
        intake = new Intake(hardwareMap, telemetry);
        indexer = new Indexer(hardwareMap, telemetry);
        shooter = new Shooter(hardwareMap, telemetry);
    }

    // Runs once when you press START
    @Override
    public void preRun() {
        follower.setPose(start);

        // Drive the route while intaking and shooting the whole time
        Command scoreFourTips = new ParallelDeadlineGroup(
                driveRoute(),
                startIntake(),
                indexer.forward(),
                shooter.shootAtRPM(TARGET_RPM)
        );

        // Turn everything off while driving to park
        Command parkAndStop = new ParallelDeadlineGroup(
                new FollowPathCommand(follower, path910Park()),
                stopIntake(),
                indexer.stop(),
                shooter.stop()
        );

        schedule(new SequentialCommandGroup(scoreFourTips, parkAndStop));
    }

    // Runs over and over until the auto ends
    @Override
    public void run() {
        follower.update();
        super.run();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    // The wait times are in milliseconds and match the .pp file
    private Command driveRoute() {
        return new SequentialCommandGroup(
                new FollowPathCommand(follower, path11Tip1intogarden()),
                new WaitCommand(300),  // Finish garden intake

                new FollowPathCommand(follower, path22Shootintoflower()),
                new WaitCommand(1800), // Empty flower, tip 2

                new FollowPathCommand(follower, path33Backoffflower()),

                new FollowPathCommand(follower, path44Sweepnorthspill()),
                new WaitCommand(100),  // Finish shots

                new FollowPathCommand(follower, path56Backuptip3()),
                new WaitCommand(700),  // Tip 3

                new FollowPathCommand(follower, path67Sweepsouthspill()),
                new WaitCommand(100),  // Finish shots

                new FollowPathCommand(follower, path78Shootandscoop()),
                new WaitCommand(250),  // Finish intake

                new FollowPathCommand(follower, path89Backuptip4()),
                new WaitCommand(700)   // Tip 4
        );
    }

    // The motor and servo commands both use the intake, so they can't run at the same time.
    // The motor command runs for 50 ms (the motor stays on after), then the servo command runs.
    private Command startIntake() {
        return new SequentialCommandGroup(
                intake.startMotor().withTimeout(50),
                intake.startServos()
        );
    }

    private Command stopIntake() {
        return new SequentialCommandGroup(
                intake.stopMotor().withTimeout(50),
                intake.stopServos()
        );
    }

    // ---------- Poses and paths from the Pedro visualizer ----------

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(60, 7.0297, 180);
    private final Pose point11Tip1intogarden = poseFactory.of(7.2, 8.8, -90);
    private final Pose point11Tip1intogardenControl1 = poseFactory.of(50, 11, 0);
    private final Pose point11Tip1intogardenControl2 = poseFactory.of(9, 24, 0);
    private final Pose point11Tip1intogardenSegment1Heading = poseFactory.of(7.2, 8.8, 180);
    private final Pose point11Tip1intogardenSegment2Start = poseFactory.of(7.2, 8.8, 180);
    private final Pose point11Tip1intogardenSegment2End = poseFactory.of(7.2, 8.8, 270);
    private final Pose point11Tip1intogardenSegment3Heading = poseFactory.of(7.2, 8.8, 270);
    private final Pose point22Shootintoflower = poseFactory.of(40.4696, 130.2754, 60);
    private final Pose point22ShootintoflowerControl1 = poseFactory.of(24, 48, 0);
    private final Pose point22ShootintoflowerControl2 = poseFactory.of(14, 98, 0);
    private final Pose point22ShootintoflowerSegment1Heading = poseFactory.of(40.4696, 130.2754, -90);
    private final Pose point22ShootintoflowerSegment2Start = poseFactory.of(40.4696, 130.2754, -90);
    private final Pose point22ShootintoflowerSegment2End = poseFactory.of(40.4696, 130.2754, 60);
    private final Pose point22ShootintoflowerSegment3Heading = poseFactory.of(40.4696, 130.2754, 60);
    private final Pose point33Backoffflower = poseFactory.of(47, 118, 0);
    private final Pose point33BackoffflowerControl1 = poseFactory.of(41, 121, 0);
    private final Pose point33BackoffflowerSegment1Heading = poseFactory.of(47, 118, 60);
    private final Pose point33BackoffflowerSegment2Start = poseFactory.of(47, 118, 60);
    private final Pose point33BackoffflowerSegment2End = poseFactory.of(47, 118, 0);
    private final Pose point44Sweepnorthspill = poseFactory.of(56.771, 18.2665, -180);
    private final Pose point44SweepnorthspillControl1 = poseFactory.of(60, 117, 0);
    private final Pose point44SweepnorthspillControl2 = poseFactory.of(61, 88, 0);
    private final Pose point44SweepnorthspillControl3 = poseFactory.of(59, 45, 0);
    private final Pose point44SweepnorthspillSegment1Start = poseFactory.of(56.771, 18.2665, 0);
    private final Pose point44SweepnorthspillSegment1End = poseFactory.of(56.771, 18.2665, -90);
    private final Pose point44SweepnorthspillSegment2Heading = poseFactory.of(56.771, 18.2665, -90);
    private final Pose point44SweepnorthspillSegment3Start = poseFactory.of(56.771, 18.2665, -90);
    private final Pose point44SweepnorthspillSegment3End = poseFactory.of(56.771, 18.2665, -180);
    private final Pose point56Backuptip3 = poseFactory.of(56.5, 18, 90);
    private final Pose point67Sweepsouthspill = poseFactory.of(57, 121, 0);
    private final Pose point67SweepsouthspillControl1 = poseFactory.of(61, 50, 0);
    private final Pose point67SweepsouthspillControl2 = poseFactory.of(62, 92, 0);
    private final Pose point67SweepsouthspillSegment1Heading = poseFactory.of(57, 121, 90);
    private final Pose point67SweepsouthspillSegment2Start = poseFactory.of(57, 121, 90);
    private final Pose point67SweepsouthspillSegment2End = poseFactory.of(57, 121, 0);
    private final Pose point78Shootandscoop = poseFactory.of(57, 102, -90);
    private final Pose point78ShootandscoopControl1 = poseFactory.of(45, 130, 0);
    private final Pose point78ShootandscoopControl2 = poseFactory.of(56, 122, 0);
    private final Pose point78ShootandscoopSegment1Start = poseFactory.of(57, 102, 0);
    private final Pose point78ShootandscoopSegment1End = poseFactory.of(57, 102, -90);
    private final Pose point78ShootandscoopSegment2Heading = poseFactory.of(57, 102, -90);
    private final Pose point89Backuptip4 = poseFactory.of(55, 124, -90);
    private final Pose point910Park = poseFactory.of(10.5617, 103.0014, -90);
    private final Pose point910ParkControl1 = poseFactory.of(32, 124, 0);

    public Path path11Tip1intogarden() {
        return Paths.curve(start, point11Tip1intogardenControl1, point11Tip1intogardenControl2, point11Tip1intogarden).heading(Interpolator.piecewise().until(0.35, Interpolator.constant(point11Tip1intogardenSegment1Heading)).until(0.85, Interpolator.linear(point11Tip1intogardenSegment2Start, point11Tip1intogardenSegment2End)).until(1, Interpolator.constant(point11Tip1intogardenSegment3Heading)));
    }

    public Path path22Shootintoflower() {
        return Paths.curve(point11Tip1intogarden, point22ShootintoflowerControl1, point22ShootintoflowerControl2, point22Shootintoflower).heading(Interpolator.piecewise().until(0.1, Interpolator.constant(point22ShootintoflowerSegment1Heading)).until(0.7, Interpolator.linear(point22ShootintoflowerSegment2Start, point22ShootintoflowerSegment2End)).until(1, Interpolator.constant(point22ShootintoflowerSegment3Heading)));
    }

    public Path path33Backoffflower() {
        return Paths.curve(point22Shootintoflower, point33BackoffflowerControl1, point33Backoffflower).heading(Interpolator.piecewise().until(0.15, Interpolator.constant(point33BackoffflowerSegment1Heading)).until(1, Interpolator.linear(point33BackoffflowerSegment2Start, point33BackoffflowerSegment2End)));
    }

    public Path path44Sweepnorthspill() {
        return Paths.curve(point33Backoffflower, point44SweepnorthspillControl1, point44SweepnorthspillControl2, point44SweepnorthspillControl3, point44Sweepnorthspill).heading(Interpolator.piecewise().until(0.33, Interpolator.linear(point44SweepnorthspillSegment1Start, point44SweepnorthspillSegment1End)).until(0.66, Interpolator.constant(point44SweepnorthspillSegment2Heading)).until(1, Interpolator.linear(point44SweepnorthspillSegment3Start, point44SweepnorthspillSegment3End)));
    }

    public Path path56Backuptip3() {
        return Paths.line(point44Sweepnorthspill, point56Backuptip3).constant(point56Backuptip3);
    }

    public Path path67Sweepsouthspill() {
        return Paths.curve(point56Backuptip3, point67SweepsouthspillControl1, point67SweepsouthspillControl2, point67Sweepsouthspill).heading(Interpolator.piecewise().until(0.74, Interpolator.constant(point67SweepsouthspillSegment1Heading)).until(1, Interpolator.linear(point67SweepsouthspillSegment2Start, point67SweepsouthspillSegment2End)));
    }

    public Path path78Shootandscoop() {
        return Paths.curve(point67Sweepsouthspill, point78ShootandscoopControl1, point78ShootandscoopControl2, point78Shootandscoop).heading(Interpolator.piecewise().until(0.65, Interpolator.linear(point78ShootandscoopSegment1Start, point78ShootandscoopSegment1End)).until(1, Interpolator.constant(point78ShootandscoopSegment2Heading)));
    }

    public Path path89Backuptip4() {
        return Paths.line(point78Shootandscoop, point89Backuptip4).constant(point89Backuptip4);
    }

    public Path path910Park() {
        return Paths.curve(point89Backuptip4, point910ParkControl1, point910Park).constant(point910Park);
    }
}
