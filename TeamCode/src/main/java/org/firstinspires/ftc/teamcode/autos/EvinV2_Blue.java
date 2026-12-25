package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.api.Paths;

import com.pedropathing.follower.Follower;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.INTAKE_FLOWER_MS;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.command.WaitCommand;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import java.util.function.Function;

@Autonomous(name = "EvinV2-Blue", group = "AutoOp")
public class EvinV2_Blue extends AutonomousOpModeTemplate {
    PoseFactory poseFactory = PoseFactory.degrees();
    Pose startPose = poseFactory.of(79.1, 126.2, 90);
    Pose redFarFlower = poseFactory.of(46.8, 128.9, 90);
    Pose redFarFlowerControl1 = poseFactory.of(46.9, 128, 0);
    Pose blueCloseFlowerStart = poseFactory.of(46.8, 128.9, 90);
    Pose blueCloseFlower = poseFactory.of(94.7, 12.6, -90);
    Pose collectPrep = poseFactory.of(83.4, 61.1, -90);
    Pose collectPrepControl1 = poseFactory.of(21.6, 27.2, 0);
    Pose collect = poseFactory.of(81.3, 9.1, -90);
    Pose blueGardenStart = poseFactory.of(81.3, 9.1, -90);
    Pose blueGarden = poseFactory.of(134.4, 131.5, 90);
    Pose blueGardenControl1 = poseFactory.of(119.8, 43.4, 0);
    Pose blueGardenControl2 = poseFactory.of(124.6, 105.9, 0);
    Pose blueGardenControl3 = poseFactory.of(91.9, 45.9657, 0);
    Pose collectPrep_2 = poseFactory.of(83.2, 81.7, 90);
    Pose collectPrep_2Control1 = poseFactory.of(79.6, 122, 0);
    Pose collect_2 = poseFactory.of(82.9, 132.6, 90);
    Pose redGardenStart = poseFactory.of(82.9, 132.6, 90);
    Pose redGarden = poseFactory.of(7.1, 10, -90);
    Pose redGardenControl1 = poseFactory.of(14.7, 114.5, 0);
    Pose redGardenControl2 = poseFactory.of(23.5, 46.6, 0);
    Pose collectPrep_3 = poseFactory.of(83.4, 61.1, -90);
    Pose collectPrep_3Control1 = poseFactory.of(53.5, 35.8, 0);
    Pose collect_3 = poseFactory.of(83.7, 9.1, -90);
    Pose parkStart = poseFactory.of(83.7, 9.1, -90);
    Pose park = poseFactory.of(130.5, 14.8, 125);
    Pose parkControl1 = poseFactory.of(78.3, 20.4, 0);

    Path redFarFlower() {
        return Paths.curve(startPose, redFarFlowerControl1, redFarFlower).constant(redFarFlower);
    }

    Path blueCloseFlower() {
        return Paths.line(blueCloseFlowerStart, blueCloseFlower).linear(blueCloseFlowerStart, blueCloseFlower);
    }

    Path collectPrep() {
        return Paths.curve(blueCloseFlower, collectPrepControl1, collectPrep).constant(collectPrep);
    }

    Path collect() {
        return Paths.line(collectPrep, collect).constant(collect);
    }

    Path blueGarden() {
        return Paths.curve(blueGardenStart, blueGardenControl1, blueGardenControl2, blueGardenControl3, blueGarden).linear(blueGardenStart, blueGarden);
    }

    Path collectPrep_2() {
        return Paths.curve(blueGarden, collectPrep_2Control1, collectPrep_2).constant(collectPrep_2);
    }

    Path collect_2() {
        return Paths.line(collectPrep_2, collect_2).constant(collect_2);
    }

    Path redGarden() {
        return Paths.curve(redGardenStart, redGardenControl1, redGardenControl2, redGarden).linear(redGardenStart, redGarden);
    }

    Path collectPrep_3() {
        return Paths.curve(redGarden, collectPrep_3Control1, collectPrep_3).constant(collectPrep_3);
    }

    Path collect_3() {
        return Paths.line(collectPrep_3, collect_3).constant(collect_3);
    }

    Path park() {
        return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
    }

    Function<Follower, SequentialCommandGroup> route =
        follower -> new SequentialCommandGroup(
            new FollowPathCommand(follower, redFarFlower()),
            new WaitCommand(INTAKE_FLOWER_MS),
            new FollowPathCommand(follower, blueCloseFlower()),
            new WaitCommand(INTAKE_FLOWER_MS),
            new FollowPathCommand(follower, collectPrep()),
            new FollowPathCommand(follower, collect()),
            new FollowPathCommand(follower, blueGarden()),
            new WaitCommand(INTAKE_FLOWER_MS),
            new FollowPathCommand(follower, collectPrep_2()),
            new FollowPathCommand(follower, collect_2()),
            new FollowPathCommand(follower, redGarden()),
            new WaitCommand(INTAKE_FLOWER_MS),
            new FollowPathCommand(follower, collectPrep_3()),
            new FollowPathCommand(follower, collect_3()),
            new FollowPathCommand(follower, park())
        );
}