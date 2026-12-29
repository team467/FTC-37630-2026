package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.api.Paths;
import com.pedropathing.paths.interpolator.Interpolator;

import static org.firstinspires.ftc.teamcode.autos.AutosConstants.INTAKE_FLOWER_MS;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.INTAKE_GARDEN_MS;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.SHOOT_MS;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.TIP_MS;

import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.Command;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.follower.Follower;
import java.util.function.Supplier;
import java.util.List;

@Autonomous(name = "Evin-BlueAlt", group = "AutoOp")
public class EvinV3_BlueAlt extends AutonomousOpModeTemplate {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    { Pose startPose = poseFactory.of(122.4, 132.7, -90); }
    private final Pose collectPrep = poseFactory.of(83.7, 132.7, -90);
    private final Pose collectPrepControl1 = poseFactory.of(103.1, 129.7, 0);
    private final Pose redFarFlower = poseFactory.of(94.7, 12.6, -90);
    private final Pose redFarFlowerControl1 = poseFactory.of(81.7, 8.3, 0);
    private final Pose collectPrep_2Start = poseFactory.of(94.7, 12.6, -90);
    private final Pose collectPrep_2 = poseFactory.of(83.7, 14.4, 90);
    private final Pose collectPrep_2Control1 = poseFactory.of(94.7, 20.6, 0);
    private final Pose closeBlueFlower = poseFactory.of(46.9, 128.9, 90);
    private final Pose closeBlueFlowerControl1 = poseFactory.of(87.9, 128.9, 0);
    private final Pose collectPrep_3 = poseFactory.of(83.7, 124.2, 270);
    private final Pose collectPrep_3Segment1Start = poseFactory.of(83.7, 124.2, 90);
    private final Pose collectPrep_3Segment1End = poseFactory.of(83.7, 124.2, 180);
    private final Pose collectPrep_3Segment2Start = poseFactory.of(83.7, 124.2, 180);
    private final Pose collectPrep_3Segment2End = poseFactory.of(83.7, 124.2, -90);
    private final Pose blueGarden = poseFactory.of(7.1, 10, -90);
    private final Pose blueGardenControl1 = poseFactory.of(91.1, 10, 0);
    private final Pose collectPrep_4 = poseFactory.of(83.7, 16.6, -270);
    private final Pose collectPrep_4Segment1Heading = poseFactory.of(83.7, 16.6, -90);
    private final Pose collectPrep_4Segment2Start = poseFactory.of(83.7, 16.6, -90);
    private final Pose collectPrep_4Segment2End = poseFactory.of(83.7, 16.6, 90);
    private final Pose redGarden = poseFactory.of(134.4, 131.5, 90);
    private final Pose redGardenControl1 = poseFactory.of(78.2, 131.5, 0);
    private final Pose redGardenControl2 = poseFactory.of(85, 91.6, 0);
    private final Pose collectPrep_5 = poseFactory.of(83.7, 124.9, 270);
    private final Pose collectPrep_5Segment1Heading = poseFactory.of(83.7, 124.9, 90);
    private final Pose collectPrep_5Segment2Start = poseFactory.of(83.7, 124.9, 90);
    private final Pose collectPrep_5Segment2End = poseFactory.of(83.7, 124.9, -90);
    private final Pose park = poseFactory.of(131.3, 15.5, -166);
    private final Pose parkControl1 = poseFactory.of(91.2, 70.7, 0);
    private final Pose parkControl2 = poseFactory.of(59.2, 15.5, 0);
    private final Pose parkSegment1Heading = poseFactory.of(131.3, 15.5, -90);
    private final Pose parkSegment2Start = poseFactory.of(131.3, 15.5, -90);
    private final Pose parkSegment2End = poseFactory.of(131.3, 15.5, 194);

    public Path collectPrep() {
        return Paths.curve(startPose, collectPrepControl1, collectPrep).constant(collectPrep);
    }

    public Path redFarFlower() {
        return Paths.curve(collectPrep, redFarFlowerControl1, redFarFlower).constant(redFarFlower);
    }

    public Path collectPrep_2() {
        return Paths.curve(collectPrep_2Start, collectPrep_2Control1, collectPrep_2).linear(collectPrep_2Start, collectPrep_2);
    }

    public Path closeBlueFlower() {
        return Paths.curve(collectPrep_2, closeBlueFlowerControl1, closeBlueFlower).constant(closeBlueFlower);
    }

    public Path collectPrep_3() {
        return Paths.line(closeBlueFlower, collectPrep_3).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(collectPrep_3Segment1Start, collectPrep_3Segment1End)).until(1, Interpolator.linear(collectPrep_3Segment2Start, collectPrep_3Segment2End)));
    }

    public Path blueGarden() {
        return Paths.curve(collectPrep_3, blueGardenControl1, blueGarden).constant(blueGarden);
    }

    public Path collectPrep_4() {
        return Paths.line(blueGarden, collectPrep_4).heading(Interpolator.piecewise().until(0.247, Interpolator.constant(collectPrep_4Segment1Heading)).until(1, Interpolator.linear(collectPrep_4Segment2Start, collectPrep_4Segment2End)));
    }

    public Path redGarden() {
        return Paths.curve(collectPrep_4, redGardenControl1, redGardenControl2, redGarden).constant(redGarden);
    }

    public Path collectPrep_5() {
        return Paths.line(redGarden, collectPrep_5).heading(Interpolator.piecewise().until(0.246, Interpolator.constant(collectPrep_5Segment1Heading)).until(1, Interpolator.linear(collectPrep_5Segment2Start, collectPrep_5Segment2End)));
    }

    public Path park() {
        return Paths.curve(collectPrep_5, parkControl1, parkControl2, park).heading(Interpolator.piecewise().until(0.529, Interpolator.constant(parkSegment1Heading)).until(1, Interpolator.linear(parkSegment2Start, parkSegment2End)));
    }

    Function<Follower, SequentialCommandGroup> route =
        follower -> new SequentialCommandGroup(
            new ParallelCommandGroup(
                new WaitCommand(3 * AutosConstants.SHOOT_MS + AutosConstants.TIP_MS),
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