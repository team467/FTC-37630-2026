package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Simple Blue 2", group = "AutoOp")
public class BlueSimpleAutoStart2 extends SimpleAuto {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(105.5, 134.4703, 0);
    private final Pose shootControl = poseFactory.of(105, 131.5, 0);
    private final Pose shoot = poseFactory.of(103.5, 129.5, 0);
    private final Pose parkControl1 = poseFactory.of(123.5, 109.5, 0);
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
