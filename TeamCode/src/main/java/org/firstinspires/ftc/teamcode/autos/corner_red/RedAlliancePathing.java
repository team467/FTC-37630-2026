package org.firstinspires.ftc.teamcode.autos.corner_red;

import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.command.WaitCommand;

import com.pedropathing.follower.Follower;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.api.Paths;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret;

public class RedAlliancePathing implements SequentialCommandGroup {
    private final PoseFactory p = PoseFactory.degrees();
    public final Pose start = p.of(62.4, 15.3, -90);
    private final Pose bFlowerLoc = p.of(94.6, 12.6, -90);
    private final Pose rFlowerLoc = p.of(46.8, 128.9, 90);
    private final Pose collectFarPrep = p.of(58.1, 80.4, 90);
    private final Pose collectFarEnd = p.of(57.8, 132.4, 90);
    private final Pose rGardenCP1 = p.of(25.1, 98.1, 57);
    private final Pose rGardenLoc = p.of(7.1, 10, -90);
    private final Pose collectClosePrep = p.of(58.3, 59.8, -90);
    private final Pose collectCloseEnd = p.of(58.6, 8.9, -90);
    private final Pose bGardenLoc = p.of(134.4, 131.5, 90);
    private final Pose park = p.of(11, 126.7, -55);

    private Path bFlower() {
        return Paths.curve(start, p.of(94.6, 13.5, -90), bFlowerLoc)
            .constant(bFlowerLoc);
    }

    private Path rFlower() {
        return Paths.line(bFlowerLoc, rFlowerLoc).linear(bFlowerLoc, rFlowerLoc);
    }

    private Path prepCollect1() {
        return Paths.curve(rFlowerLoc, p.of(119.9, 114.3, 90), collectFarPrep)
            .constant(collectFarPrep);
    }

    private Path collect1() {
        return Paths.line(collectFarPrep, collectFarEnd).constant(collectFarEnd);
    }

    private Path rGarden() {
        return Paths.curve(
            collectFarEnd, rGardenCP1, p.of(16.9, 35.6, 57), rGardenLoc
        ).heading(Interpolator.piecewise()
            .until(0.05, Interpolator.linear(collectFarEnd, rGardenCP1))
            .until(1, Interpolator.linear(rGardenCP1, rGardenLoc))
        );
    }

    private Path prepCollect2() {
        return Paths.curve(rGardenLoc, p.of(61.9, 19.5, -90), collectClosePrep)
            .constant(collectClosePrep);
    }

    private Path collect2() {
        return Paths.line(collectClosePrep, collectCloseEnd).constant(collectCloseEnd);
    }

    private Path bGarden() {
        return Paths.curve(
            collectCloseEnd,
            p.of(126.8, 27, 90),
            p.of(118, 94.9, 90),
            bGardenLoc
        ).linear(collectCloseEnd, bGardenLoc);
    }

    private Path prepCollect3() {
        return Paths.line(bGardenLoc, collectFarPrep).constant(collectFarPrep);
    }

    private Path park() {
        return Paths.curve(collectFarEnd, p.of(62.8, 121.7, -55), park)
            .linear(collectFarEnd, park);
    }

    private final long INTAKE_FLOWER_MS = 2000;
    private Follower follower;
    private Drive drive;
    private Intake intake;
    private Indexer indexer;
    private Turret shooter;

    public RedAlliancePathing(
        Follower follower,
        Drive drive,
        Intake intake,
        Indexer indexer,
        Turret shooter
    ) {
        addCommands(
            // Start Intake, Indexer, & Turret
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
        addRequirements(drive, intake, indexer, shooter);
    }
}