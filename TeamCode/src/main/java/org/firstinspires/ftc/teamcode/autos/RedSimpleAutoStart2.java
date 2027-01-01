package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Simple Red 2", group = "AutoOp")
public class RedSimpleAutoStart2 extends SimpleAuto {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(36, 7.0297, 180);
    private final Pose shootControl = poseFactory.of(36.5, 10, 0);
    private final Pose shoot = poseFactory.of(38, 12, 180);
    private final Pose parkControl1 = poseFactory.of(18, 32, 0);
    private final Pose parkControl2 = poseFactory.of(28, 118, 0);
    private final Pose park = poseFactory.of(10.2, 126, 14);

    @Override
    protected boolean isRed() {
        return true;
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
