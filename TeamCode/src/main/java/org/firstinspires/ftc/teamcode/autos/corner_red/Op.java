package org.firstinspires.ftc.teamcode.autos.corner_red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.CommandOpMode;

import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret;

@Autonomous(name = "Evin", group = "AutoOp")
public class Op extends CommandOpMode {
    private Follower follower;
    private Drive drive;
    private Intake intake;
    private Indexer indexer;
    private Turret turret;

    @Override
    public void initialize() {
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        drive = new Drive();
        intake = new Intake();
        indexer = new Indexer();
        turret = new Turret();
        schedule(new RedAlliancePathing(follower, drive, intake, indexer, turret));
    }

    @Override
    public void run() {
        super.run();
        follower.update();
    }
}
/*
public class AutoMode {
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
}*/