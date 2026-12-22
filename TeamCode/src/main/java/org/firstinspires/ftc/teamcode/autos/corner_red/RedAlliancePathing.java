package org.firstinspires.ftc.teamcode.autos.corner_red;

import com.pedropathing.follower.Follower;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.api.Paths;

import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;
public class RedAlliancePathing {
    private Follower follower;
    private Drive drive;
    private Intake intake;
    private Indexer indexer;
    private Shooter shooter;

    private final PoseFactory p = PoseFactory.degrees();
    private final Pose start = p.of(62.4, 15.3, -90);
    private final Pose bFlowerLoc = p.of(94.6, 12.6, -90);
    private final Pose rFlowerLoc = p.of(46.8, 128.9, 90);
    private final Pose collect1CP = p.of(119.9, 114.3, 90);
    private final Pose collectFarPrep = p.of(58.1, 80.4, 90);
    private final Pose collectFarEnd = p.of(57.8, 132.4, 90);
    private final Pose rGardenCP1 = p.of(25.1, 98.1, 57);
    private final Pose rGardenCP2 = p.of(16.9, 35.6, 57);
    private final Pose rGardenLoc = p.of(7.1, 10, -90);
    private final Pose collect2CP = p.of(61.9, 19.5, -90);
    private final Pose collectClosePrep = p.of(58.3, 59.8, -90);
    private final Pose collectCloseEnd = p.of(58.6, 8.9, -90);
    private final Pose bGardenCP1 = p.of(126.8, 27, 90);
    private final Pose bGardenCP2 = p.of(118, 94.9, 90);
    private final Pose bGardenLoc = p.of(134.4, 131.5, 90);
    private final Pose parkCP = p.of(62.8, 121.7, -55);
    private final Pose park = p.of(11, 126.7, -55);

    private Path bFlower() {
        return Paths.curve(start, p.of(94.6, 13.5, -90), bFlowerLoc).constant(bFlowerLoc);
    }

    private Path rFlower() {
        return Paths.line(bFlowerLoc, rFlowerLoc).linear(bFlowerLoc, rFlowerLoc);
    }

    private Path prepCollect1() {
        return Paths.curve(rFlowerLoc, collect1CP, collectFarPrep).constant(collectFarPrep);
    }

    private Path collect1() {
        return Paths.line(collectFarPrep, collectFarEnd).constant(collectFarEnd);
    }

    private Path rGarden() {
        return Paths.curve(collectFarEnd, rGardenCP1, rGardenCP2, rGardenLoc).heading(
            Interpolator.piecewise()
                .until(0.05, Interpolator.linear(collectFarEnd, rGardenCP1))
                .until(1, Interpolator.linear(rGardenCP1, rGardenLoc))
        );
    }

    private Path prepCollect2() {
        return Paths.curve(rGardenLoc, collect2CP, collectClosePrep).constant(collectClosePrep);
    }

    private Path collect2() {
        return Paths.line(collectClosePrep, collectCloseEnd).constant(collectCloseEnd);
    }

    private Path bGarden() {
        return Paths.curve(collectCloseEnd, bGardenCP1, bGardenCP2, bGardenLoc)
            .linear(collectCloseEnd, bGardenLoc);
    }

    private Path prepCollect3() {
        return Paths.line(bGardenLoc, collectFarPrep).constant(collectFarPrep);
    }

    private Path park() {
        return Paths.curve(collectFarEnd, parkCP, park).linear(collectFarEnd, park);
    }

    public void init(HardwareMap hardwareMap) {
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
    }

    public void loop() {
        follower.update();
    }
}




public class AutoMode {


    // Your original Red Alliance Poses
    private final Pose startRed = new Pose(10.0, 43.3, Math.toRadians(-90));
    private final Pose endRed = new Pose(10.21, 7.26, Math.toRadians(-90));
    private final Pose endPosRed = new Pose(10.23, 21.13, Math.toRadians(-90));
    private final Pose endTurnRed = new Pose(57.58, 27.17, Math.toRadians(-90));
    private final Pose endShootRed = new Pose(57.47, 37.09, Math.toRadians(-90));
    private static final double SHOOTER_SPINUP_SECONDS = 2;

    @Override
    public void init() {
        CommandScheduler.getInstance().reset();
        follower = new Follower(HardwareMap hardwareMap);
        follower.setPose(startRed);
        driveSubsystem = new Drive();
        intakeSubsystem = new Intake(hardwareMap);
        shooterSubsystem = new Shooter();
        shooterSubsystem.init(hardwareMap);
        Path path0 = Paths.line(startRed, endRed).tangent();
        Path path1 = Paths.line(endRed, endPosRed).tangent();
        Path path2 = Paths.line(endPosRed, endTurnRed).tangent();
        Path path3 = Paths.line(endTurnRed, endShootRed).tangent();
        SequentialCommandGroup autoGroup = new SequentialCommandGroup(
                new FollowPathCommand(follower, path0),
                new FollowPathCommand(follower, path1),
                new FollowPathCommand(follower, path2),
                new FollowPathCommand(follower, path3),
                new WaitCommand(SHOOTER_SPINUP_SECONDS),
                new InstantCommand(() -> shooterSubsystem.setVelocityRPM(3000)));

        CommandScheduler.getInstance().schedule(autoGroup);
    }
    @Override
    public void loop() {

        CommandScheduler.getInstance().run();

        follower.update();


    }
}