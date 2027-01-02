package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.api.Paths;
import com.pedropathing.paths.interpolator.Interpolator;

import static org.firstinspires.ftc.teamcode.autos.AutosConstants.SHOOT_MS;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.TIP_MS;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.INTAKE_FLOWER_MS;

import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "EvinV4-Red", group = "AutoOps")
public class EvinV4_Red extends AutonomousOpModeTemplate {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    { startPose = poseFactory.of(46.6, 8.8, 90); }
    private final Pose collectPrep = poseFactory.of(57.8, 8.8, 90);
    private final Pose collectPrepControl1 = poseFactory.of(46.6, 11, 0);
    private final Pose farFlower = poseFactory.of(46.8, 128.9, 90);
    private final Pose farFlowerControl1 = poseFactory.of(59.8, 133.2, 0);
    private final Pose collectPrep_2 = poseFactory.of(57.8, 124.9, 270);
    private final Pose collectPrep_2Segment1Heading = poseFactory.of(57.8, 124.9, 90);
    private final Pose collectPrep_2Segment2Start = poseFactory.of(57.8, 124.9, 90);
    private final Pose collectPrep_2Segment2End = poseFactory.of(57.8, 124.9, -90);
    private final Pose garden = poseFactory.of(7.1, 10, -90);
    private final Pose gardenControl1 = poseFactory.of(63.3, 10, 0);
    private final Pose gardenControl2 = poseFactory.of(56.5, 49.9, 0);
    private final Pose collectPrep_3 = poseFactory.of(57.8, 14.4, -270);
    private final Pose collectPrep_3Segment1Heading = poseFactory.of(57.8, 14.4, -90);
    private final Pose collectPrep_3Segment2Start = poseFactory.of(57.8, 14.4, -90);
    private final Pose collectPrep_3Segment2End = poseFactory.of(57.8, 14.4, 90);
    private final Pose collect = poseFactory.of(57.8, 120, 120);
    private final Pose collectSegment1Heading = poseFactory.of(57.8, 120, 90);
    private final Pose collectSegment2Start = poseFactory.of(57.8, 120, 90);
    private final Pose collectSegment2End = poseFactory.of(57.8, 120, 120);
    private final Pose closeFlowerStart = poseFactory.of(57.8, 120, 120);
    private final Pose closeFlower = poseFactory.of(12.6, 46.7, 180);
    private final Pose closeFlowerControl1 = poseFactory.of(29.7229, 101.44, 0);
    private final Pose collectPrep_4Start = poseFactory.of(12.6, 46.7, 180);
    private final Pose collectPrep_4 = poseFactory.of(57.8, 130.2, -90);
    private final Pose collectPrep_4Control1 = poseFactory.of(34.6, 96.4, 0);
    private final Pose park = poseFactory.of(10.2, 126, 14);
    private final Pose parkControl1 = poseFactory.of(59.8, 0, 0);
    private final Pose parkControl2 = poseFactory.of(59.8, 0, 0);
    private final Pose parkControl3 = poseFactory.of(0, 0, 0);
    private final Pose parkControl4 = poseFactory.of(97.7, 73.8, 0);
    private final Pose parkControl5 = poseFactory.of(0, 0, 0);
    private final Pose parkControl6 = poseFactory.of(20.1004, 125.6, 0);
    private final Pose parkSegment2Start = poseFactory.of(10.2, 126, 100.3479);
    private final Pose parkSegment2End = poseFactory.of(10.2, 126, 14);

    Path collectPrep() {
        return Paths.curve(startPose, collectPrepControl1, collectPrep).constant(collectPrep);
    }

    Path farFlower() {
        return Paths.curve(collectPrep, farFlowerControl1, farFlower).constant(farFlower);
    }

    Path collectPrep_2() { return Paths.line(farFlower, collectPrep_2)
        .heading(Interpolator.piecewise()
            .until(0.306, Interpolator.constant(collectPrep_2Segment1Heading))
            .until(1, Interpolator.linear(collectPrep_2Segment2Start, collectPrep_2Segment2End))
        );
    }

    Path garden() {
        return Paths.curve(collectPrep_2, gardenControl1, gardenControl2, garden).constant(garden);
    }

    Path collectPrep_3() { return Paths.line(garden, collectPrep_3).heading(Interpolator.piecewise()
        .until(0.5, Interpolator.constant(collectPrep_3Segment1Heading))
        .until(1, Interpolator.linear(collectPrep_3Segment2Start, collectPrep_3Segment2End))
    ); }

    Path collect() { return Paths.line(collectPrep_3, collect).heading(Interpolator.piecewise()
        .until(0.638, Interpolator.constant(collectSegment1Heading))
        .until(1, Interpolator.linear(collectSegment2Start, collectSegment2End))
    ); }

    Path closeFlower() { return Paths.curve(closeFlowerStart, closeFlowerControl1, closeFlower)
        .linear(closeFlowerStart, closeFlower); }

    Path collectPrep_4() {
        return Paths.curve(collectPrep_4Start, collectPrep_4Control1, collectPrep_4)
            .linear(collectPrep_4Start, collectPrep_4);
    }

    Path park() {
        return Paths.curve(
            collectPrep_4, parkControl1, parkControl2, parkControl3,
            parkControl4, parkControl5, parkControl6, park
        ).heading(Interpolator.piecewise()
            .until(0.9, Interpolator.tangent)
            .until(1, Interpolator.linear(parkSegment2Start, parkSegment2End))
        );
    }

    {
        route =
            follower -> new SequentialCommandGroup(
                Cell.AUDIENCE_SIDE_RED.aim(this),
                new ParallelCommandGroup(
                    new FollowPathCommand(follower, collectPrep()),
                    new WaitCommand(3 * SHOOT_MS + TIP_MS)
                ),
                Cell.SCORING_SIDE_RED.aim(this),
                new ParallelCommandGroup(
                    new SequentialCommandGroup(
                        new ParallelCommandGroup(
                            new FollowPathCommand(follower, farFlower()),
                            flowerIntake(true, 0.9)
                        ),
                        new WaitCommand(INTAKE_FLOWER_MS),
                        new ParallelCommandGroup(
                            new FollowPathCommand(follower, collectPrep_2()),
                            flowerIntake(false, 0.1)
                        )
                    ),
                    new SequentialCommandGroup(
                        new WaitUntilCommand(this.canShoot),
                        new WaitCommand(8 * SHOOT_MS + TIP_MS)
                    )
                ),
                Cell.AUDIENCE_SIDE_RED.aim(this),
                new ParallelCommandGroup(
                    new SequentialCommandGroup(
                        new FollowPathCommand(follower, garden()),
                        new WaitCommand(AutosConstants.INTAKE_GARDEN_MS),
                        new FollowPathCommand(follower, collectPrep_3())
                    ),
                    new SequentialCommandGroup(
                        new WaitUntilCommand(this.canShoot),
                        new WaitCommand(8 * SHOOT_MS + TIP_MS)
                    )
                ),
                Cell.SCORING_SIDE_RED.aim(this),
                new ParallelCommandGroup(
                    new FollowPathCommand(follower, collect()),
                    new SequentialCommandGroup(
                        new WaitUntilCommand(this.canShoot),
                        new WaitCommand(4 * SHOOT_MS)
                    )
                ),
                new ParallelCommandGroup(
                    new FollowPathCommand(follower, closeFlower()),
                    flowerIntake(true, 0.9)
                ),
                new WaitCommand(INTAKE_FLOWER_MS),
                new ParallelCommandGroup(
                    new FollowPathCommand(follower, park()),
                    flowerIntake(false, 0.1)
                )
            );
    }
}