package org.firstinspires.ftc.teamcode.autos;

import java.util.function.Function;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.CommandOpMode;

import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;

import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret;

public class AutonomousOpModeTemplate extends CommandOpMode {
    private Follower follower;
    private Intake intake;
    private Indexer indexer;
    private Turret turret;
    protected Pose startPose;
    protected Function<Follower, SequentialCommandGroup> route;

    @Override
    public void initialize() {
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
        intake = new Intake(hardwareMap, telemetry);
        indexer = new Indexer(hardwareMap, telemetry);
        turret = new Turret();
        schedule(new SequentialCommandGroup(
            new ParallelDeadlineGroup(
                route.apply(follower),
                indexer.forward(),
                intake.startMotor(),
                intake.startServos(),
                turret./* Insert command that only shoots at up-turned cell & only if its in range. */
            ),
            new ParallelCommandGroup(
                indexer.stop(),
                intake.stopMotor(),
                intake.stopServos()
            )
        ));
    }

    @Override
    public void run() {
        follower.update();
        telemetry.update();
        super.run();
    }
}