package org.firstinspires.ftc.teamcode.autos;

import com.seattlesolvers.solverslib.command.CommandOpMode;
import java.util.function.BooleanSupplier;
import java.util.function.Function;
import java.util.function.Supplier;
import com.pedropathing.math.Pose;

import com.seattlesolvers.solverslib.command.Command;
import static com.seattlesolvers.solverslib.command.Commands.runOnce;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;

import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;

public abstract class AutonomousOpModeTemplate extends CommandOpMode {
    private Follower follower;
    private Intake intake;
    private Indexer indexer;
    private Shooter shooter;
    private Turret turret;

    protected Pose startPose;
    protected Function<Follower, SequentialCommandGroup> route;

    private boolean ending = false;
    
    Cell targetCell;
    private Supplier<Double> targetXSupplier;
    private Supplier<Double> targetYSupplier;
    double targetX;
    double targetY;
    private Supplier<Double> xSupplier;
    private Supplier<Double> ySupplier;
    private double x;
    private double y;
    private double heading;

    protected BooleanSupplier canShoot = () -> {
        if (!turret.isAtTarget(AutosConstants.AIM_TOLERANCE_DEGREES)) { return false; }
        if (!shooter.isAtTargetVelocity()) { return false; }
        // Checks whether the robot could effectively shoot at the target
        double x = this.x + 3.137269 * Math.cos(this.heading);
        double y = this.y + 3.137269 * Math.sin(this.heading);
        if (this.targetCell == Cell.SCORING_SIDE_RED) { y = 141.5 - y; }
        if (this.targetCell == Cell.AUDIENCE_SIDE_BLUE) { x = 141.5 - x; }
        if (this.targetCell == Cell.SCORING_SIDE_BLUE) { y = 141.5 - y; x = 141.5 - x; }
        if (x < 49.2) { return (y <= ((23 * x)/191) + (double) (16695/382)); }
        else if (x <= 66.4) { return (y <= 49.4); }
        else { return (y <= ((-23 * x)/(191)) + (double) (110063 / 1910)); }
    };

    protected Command flowerIntake(boolean status, double wait) {
        if (status) { return runOnce(() -> {
            while (follower.completion() <= wait) {}
            intake.flowerIntake(true);
        });}
        else { return runOnce(() -> {
            while (follower.completion() <= wait) {}
            intake.flowerIntake(false);
        });}
    }

    private void updatePos() { Pose pose = follower.pose();
        x = pose.x(); y = pose.y(); heading = pose.heading();
    }

    private ParallelDeadlineGroup main;

    @Override
    public void initialize() {
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        intake = new Intake(hardwareMap, telemetry);
        indexer = new Indexer(hardwareMap, telemetry);
        turret = new Turret();
        turret.init();
        shooter = new Shooter(hardwareMap, telemetry);

        targetXSupplier = () -> (targetX);
        targetYSupplier = () -> (targetY);
        xSupplier = () -> (x);
        ySupplier = () -> (y);

        main = new ParallelDeadlineGroup(
            new WaitCommand(30000),
            route.apply(follower),
            new RunCommand(this::updatePos),
            new ConditionalCommand(
                indexer.forward(),
                indexer.stop(),
                canShoot
            ),
            intake.intake(),
            turret.shoot(
                xSupplier, ySupplier,
                targetXSupplier, targetYSupplier
            ),
            new RunCommand(telemetry::update)
        );

        schedule(main);
    }

    @Override
    public void initialize_loop() { follower.setPose(startPose); }

    @Override
    public void run() {
        follower.update();
        if (main.isFinished() && !ending) {
            schedule(indexer.stop());
            ending = true;
        }
        super.run();
    }
}
