package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.api.Paths;
import com.pedropathing.paths.interpolator.Interpolator;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import static org.firstinspires.ftc.teamcode.autos.EvinV3OpMode_routePiece.opModeRoute;
import java.util.List;

@Autonomous(name = "Evin-RedAlt", group = "AutoOp")
public class EvinV3_RedAlt extends AutonomousOpModeTemplate {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    { startPose = poseFactory.of(17.6, 8.8, 90); }
    private final Pose collectPrep = poseFactory.of(57.8, 18.6, -270);
    private final Pose collectPrepSegment1Heading = poseFactory.of(57.8, 18.6, -90);
    private final Pose collectPrepSegment2Start = poseFactory.of(57.8, 18.6, -90);
    private final Pose collectPrepSegment2End = poseFactory.of(57.8, 18.6, 90);
    private final Pose redFarFlower = poseFactory.of(46.8, 128.9, 90);
    private final Pose redFarFlowerControl1 = poseFactory.of(59.8, 130.1, 0);
    private final Pose collectPrep_2Start = poseFactory.of(46.8, 128.9, 90);
    private final Pose collectPrep_2 = poseFactory.of(57.8, 127.1, -90);
    private final Pose collectPrep_2Control1 = poseFactory.of(47.2786, 121.9088, 0);
    private final Pose closeBlueFlower = poseFactory.of(94.6, 12.6, -90);
    private final Pose closeBlueFlowerControl1 = poseFactory.of(53.6, 12.6, 0);
    private final Pose collectPrep_3 = poseFactory.of(57.8, 17.3, 90);
    private final Pose collectPrep_3Segment1Start = poseFactory.of(57.8, 17.3, -90);
    private final Pose collectPrep_3Segment1End = poseFactory.of(57.8, 17.3, 0);
    private final Pose collectPrep_3Segment2Start = poseFactory.of(57.8, 17.3, 0);
    private final Pose collectPrep_3Segment2End = poseFactory.of(57.8, 17.3, 90);
    private final Pose blueGarden = poseFactory.of(134.4, 131.5, 90);
    private final Pose blueGardenControl1 = poseFactory.of(50.4, 131.5, 0);
    private final Pose collectPrep_4 = poseFactory.of(57.8, 124.9, 270);
    private final Pose collectPrep_4Segment1Heading = poseFactory.of(57.8, 124.9, 90);
    private final Pose collectPrep_4Segment2Start = poseFactory.of(57.8, 124.9, 90);
    private final Pose collectPrep_4Segment2End = poseFactory.of(57.8, 124.9, -90);
    private final Pose redGarden = poseFactory.of(7.1, 10, -90);
    private final Pose redGardenControl1 = poseFactory.of(63.3, 10, 0);
    private final Pose redGardenControl2 = poseFactory.of(56.5, 49.9, 0);
    private final Pose collectPrep_5 = poseFactory.of(57.8, 16.6, -270);
    private final Pose collectPrep_5Segment1Heading = poseFactory.of(57.8, 16.6, -90);
    private final Pose collectPrep_5Segment2Start = poseFactory.of(57.8, 16.6, -90);
    private final Pose collectPrep_5Segment2End = poseFactory.of(57.8, 16.6, 90);
    private final Pose park = poseFactory.of(10.2, 126, 14);
    private final Pose parkControl1 = poseFactory.of(50.3, 70.8, 0);
    private final Pose parkControl2 = poseFactory.of(82.3, 126, 0);
    private final Pose parkSegment1Heading = poseFactory.of(10.2, 126, 90);
    private final Pose parkSegment2Start = poseFactory.of(10.2, 126, 90);
    private final Pose parkSegment2End = poseFactory.of(10.2, 126, 14);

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

    {
        route = opModeRoute((byte) 0, this, List.of(
            this::collectPrep,
            this::redFarFlower,
            this::collectPrep_2,
            this::closeBlueFlower,
            this::collectPrep_3,
            this::blueGarden,
            this::collectPrep_4,
            this::redGarden,
            this::collectPrep_5,
            this::park
        ));
    }
}