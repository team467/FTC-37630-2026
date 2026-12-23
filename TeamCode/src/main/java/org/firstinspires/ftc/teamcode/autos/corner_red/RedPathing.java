package org.firstinspires.ftc.teamcode.autos.corner_red;

import com.pedropathing.follower.Follower;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.INTAKE_FLOWER_MS;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.api.Paths;
import com.pedropathing.paths.interpolator.Interpolator;

import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.command.WaitCommand;

public class RedPathing {
    static final PoseFactory p = PoseFactory.degrees();
    static final Pose start = p.of(62.4, 15.3, -90);
    static final Pose bFlowerLoc = p.of(94.6, 12.6, -90);
    static final Pose rFlowerLoc = p.of(46.8, 128.9, 90);
    static final Pose collectFarPrep = p.of(58.1, 80.4, 90);
    static final Pose collectFarEnd = p.of(57.8, 132.4, 90);
    static final Pose rGardenCP1 = p.of(25.1, 98.1, 57);
    static final Pose rGardenLoc = p.of(7.1, 10, -90);
    static final Pose collectClosePrep = p.of(58.3, 59.8, -90);
    static final Pose collectCloseEnd = p.of(58.6, 8.9, -90);
    static final Pose bGardenLoc = p.of(134.4, 131.5, 90);
    static final Pose park = p.of(11, 126.7, -55);

    static Path bFlower() {
        return Paths.curve(start, p.of(94.6, 13.5, -90), bFlowerLoc)
            .constant(bFlowerLoc);
    }
    static Path rFlower() {
        return Paths.line(bFlowerLoc, rFlowerLoc).linear(bFlowerLoc, rFlowerLoc);
    }

    static Path prepCollect1() {
        return Paths.curve(rFlowerLoc, p.of(119.9, 114.3, 90), collectFarPrep)
                .constant(collectFarPrep);
    }

    static Path collect1() {
        return Paths.line(collectFarPrep, collectFarEnd).constant(collectFarEnd);
    }

    static Path rGarden() {
        return Paths.curve(
                collectFarEnd, rGardenCP1, p.of(16.9, 35.6, 57), rGardenLoc
        ).heading(Interpolator.piecewise()
                .until(0.05, Interpolator.linear(collectFarEnd, rGardenCP1))
                .until(1, Interpolator.linear(rGardenCP1, rGardenLoc))
        );
    }

    static Path prepCollect2() {
        return Paths.curve(rGardenLoc, p.of(61.9, 19.5, -90), collectClosePrep)
                .constant(collectClosePrep);
    }

    static Path collect2() {
        return Paths.line(collectClosePrep, collectCloseEnd).constant(collectCloseEnd);
    }

    static Path bGarden() {
        return Paths.curve(
                collectCloseEnd,
                p.of(126.8, 27, 90),
                p.of(118, 94.9, 90),
                bGardenLoc
        ).linear(collectCloseEnd, bGardenLoc);
    }

    static Path prepCollect3() {
        return Paths.line(bGardenLoc, collectFarPrep).constant(collectFarPrep);
    }

    static Path park() {
        return Paths.curve(collectFarEnd, p.of(62.8, 121.7, -55), park)
                .linear(collectFarEnd, park);
    }

    static SequentialCommandGroup route(Follower follower) {
        return new SequentialCommandGroup(
            new FollowPathCommand(follower, bFlower()),
            new WaitCommand(INTAKE_FLOWER_MS),
            new FollowPathCommand(follower, rFlower()),
            new WaitCommand(INTAKE_FLOWER_MS),
            new FollowPathCommand(follower, prepCollect1()),
            new FollowPathCommand(follower, collect1()),
            new FollowPathCommand(follower, rGarden()),
            new WaitCommand(INTAKE_FLOWER_MS),
            new FollowPathCommand(follower, prepCollect2()),
            new FollowPathCommand(follower, collect2()),
            new FollowPathCommand(follower, bGarden()),
            new WaitCommand(INTAKE_FLOWER_MS),
            new FollowPathCommand(follower, prepCollect3()),
            new FollowPathCommand(follower, collect1()),
            new FollowPathCommand(follower, park())
        );
    }
}
