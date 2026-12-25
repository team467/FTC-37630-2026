package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.api.Paths;
import com.pedropathing.paths.interpolator.Interpolator;

import com.pedropathing.follower.Follower;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.INTAKE_FLOWER_MS;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.INTAKE_GARDEN_MS;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.SHOOT_MS;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.TIP_MS;

import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.command.WaitCommand;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import java.util.function.Function;

@Autonomous(name = "EvinV3-RedAlt", group = "AutoOp")
public class EvinV3_RedAlt extends AutonomousOpModeTemplate {
    PoseFactory poseFactory = PoseFactory.degrees();

    Pose startPose = poseFactory.of(17.6, 8.8, 90);
    Pose collectPrep = poseFactory.of(57.8, 18.6, -270);
    Pose collectPrepSegment1Heading = poseFactory.of(57.8, 18.6, -90);
    Pose collectPrepSegment2Start = poseFactory.of(57.8, 18.6, -90);
    Pose collectPrepSegment2End = poseFactory.of(57.8, 18.6, 90);
    Pose redFarFlower = poseFactory.of(46.8, 128.9, 90);
    Pose redFarFlowerControl1 = poseFactory.of(59.8, 130.1, 0);
    Pose collectPrep_2Start = poseFactory.of(46.8, 128.9, 90);
    Pose collectPrep_2 = poseFactory.of(57.8, 127.1, -90);
    Pose collectPrep_2Control1 = poseFactory.of(47.2786, 121.9088, 0);
    Pose closeBlueFlower = poseFactory.of(94.6, 12.6, -90);
    Pose closeBlueFlowerControl1 = poseFactory.of(53.6, 12.6, 0);
    Pose collectPrep_3 = poseFactory.of(57.8, 17.3, 90);
    Pose collectPrep_3Segment1Start = poseFactory.of(57.8, 17.3, -90);
    Pose collectPrep_3Segment1End = poseFactory.of(57.8, 17.3, 0);
    Pose collectPrep_3Segment2Start = poseFactory.of(57.8, 17.3, 0);
    Pose collectPrep_3Segment2End = poseFactory.of(57.8, 17.3, 90);
    Pose blueGarden = poseFactory.of(134.4, 131.5, 90);
    Pose blueGardenControl1 = poseFactory.of(50.4, 131.5, 0);
    Pose collectPrep_4 = poseFactory.of(57.8, 124.9, 270);
    Pose collectPrep_4Segment1Heading = poseFactory.of(57.8, 124.9, 90);
    Pose collectPrep_4Segment2Start = poseFactory.of(57.8, 124.9, 90);
    Pose collectPrep_4Segment2End = poseFactory.of(57.8, 124.9, -90);
    Pose redGarden = poseFactory.of(7.1, 10, -90);
    Pose redGardenControl1 = poseFactory.of(63.3, 10, 0);
    Pose redGardenControl2 = poseFactory.of(56.5, 49.9, 0);
    Pose collectPrep_5 = poseFactory.of(57.8, 16.6, -270);
    Pose collectPrep_5Segment1Heading = poseFactory.of(57.8, 16.6, -90);
    Pose collectPrep_5Segment2Start = poseFactory.of(57.8, 16.6, -90);
    Pose collectPrep_5Segment2End = poseFactory.of(57.8, 16.6, 90);
    Pose park = poseFactory.of(10.2, 126, 14);
    Pose parkControl1 = poseFactory.of(50.3, 70.8, 0);
    Pose parkControl2 = poseFactory.of(82.3, 126, 0);
    Pose parkSegment1Heading = poseFactory.of(10.2, 126, 90);
    Pose parkSegment2Start = poseFactory.of(10.2, 126, 90);
    Pose parkSegment2End = poseFactory.of(10.2, 126, 14);

    Path collectPrep() {
        return Paths.line(startPose, collectPrep).heading(Interpolator.piecewise().until(0.25, Interpolator.constant(collectPrepSegment1Heading)).until(1, Interpolator.linear(collectPrepSegment2Start, collectPrepSegment2End)));
    }

    Path redFarFlower() {
        return Paths.curve(collectPrep, redFarFlowerControl1, redFarFlower).constant(redFarFlower);
    }

    Path collectPrep_2() {
        return Paths.curve(collectPrep_2Start, collectPrep_2Control1, collectPrep_2).linear(collectPrep_2Start, collectPrep_2);
    }

    Path closeBlueFlower() {
        return Paths.curve(collectPrep_2, closeBlueFlowerControl1, closeBlueFlower).constant(closeBlueFlower);
    }

    Path collectPrep_3() {
        return Paths.line(closeBlueFlower, collectPrep_3).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(collectPrep_3Segment1Start, collectPrep_3Segment1End)).until(1, Interpolator.linear(collectPrep_3Segment2Start, collectPrep_3Segment2End)));
    }

    Path blueGarden() {
        return Paths.curve(collectPrep_3, blueGardenControl1, blueGarden).constant(blueGarden);
    }

    Path collectPrep_4() {
        return Paths.line(blueGarden, collectPrep_4).heading(Interpolator.piecewise().until(0.247, Interpolator.constant(collectPrep_4Segment1Heading)).until(1, Interpolator.linear(collectPrep_4Segment2Start, collectPrep_4Segment2End)));
    }

    Path redGarden() {
        return Paths.curve(collectPrep_4, redGardenControl1, redGardenControl2, redGarden).constant(redGarden);
    }

    Path collectPrep_5() {
        return Paths.line(redGarden, collectPrep_5).heading(Interpolator.piecewise().until(0.246, Interpolator.constant(collectPrep_5Segment1Heading)).until(1, Interpolator.linear(collectPrep_5Segment2Start, collectPrep_5Segment2End)));
    }

    Path park() {
        return Paths.curve(collectPrep_5, parkControl1, parkControl2, park).heading(Interpolator.piecewise().until(0.57, Interpolator.constant(parkSegment1Heading)).until(1, Interpolator.linear(parkSegment2Start, parkSegment2End)));
    }

    Function<Follower, SequentialCommandGroup> route =
        follower -> new SequentialCommandGroup(
            new ParallelCommandGroup(
                    new WaitCommand(3 * SHOOT_MS + TIP_MS),
                    new FollowPathCommand(follower, collectPrep())
            ),
            new FollowPathCommand(follower, redFarFlower()),
            new WaitCommand(INTAKE_FLOWER_MS),
            new FollowPathCommand(follower, collectPrep_2()),
            new FollowPathCommand(follower, closeBlueFlower()),
            new WaitCommand(INTAKE_FLOWER_MS),
            new FollowPathCommand(follower, collectPrep_3()),
            new FollowPathCommand(follower, blueGarden()),
            new WaitCommand(INTAKE_GARDEN_MS),
            new FollowPathCommand(follower, collectPrep_4()),
            new FollowPathCommand(follower, redGarden()),
            new WaitCommand(INTAKE_GARDEN_MS),
            new FollowPathCommand(follower, collectPrep_5()),
            new FollowPathCommand(follower, park())
        );
}