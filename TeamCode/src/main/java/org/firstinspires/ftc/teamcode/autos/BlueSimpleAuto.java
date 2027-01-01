package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Simple Blue 1", group = "AutoOp")
public class BlueSimpleAuto extends SimpleAuto {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(81.5, 134.4703, 0);
    private final Pose shootControl = poseFactory.of(86.5, 132, 0);
    private final Pose shoot = poseFactory.of(94.5, 132.5, 0);
    private final Pose parkControl1 = poseFactory.of(121.5, 111.5, 0);
    private final Pose parkControl2 = poseFactory.of(113.5, 23.5, 0);
    private final Pose park = poseFactory.of(131.3, 15.5, 194);

    @Override
    protected boolean isRed() {
        return false;
    }

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    protected Path shootPath() {
        return Paths.curve(start, shootControl, shoot).constant(shoot);
    }

    @Override
    protected Path parkPath() {
        return Paths.curve(shoot, parkControl1, parkControl2, park)
                .heading(turnWhileParking(shoot, park));
    }
}
