package org.firstinspires.ftc.teamcode.mechanisms;

import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.TARGET_RPM;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.vision.Vision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp (name = "Orchestrator")
public class Orchestrator extends OpMode {

    private final Drive drive = new Drive();
    private Indexer indexer;
    private Shooter shooter;

    private Vision vision;
    private Intake intake;

    private boolean intakeOn = false;
    private boolean lastIntakeOn = false;
    private boolean lastA = false;

    private boolean shooterOn = false;
    private boolean lastRightBumper = false;

    private boolean indexerRunning = false;

    @Override
    public void init() {
        drive.init(hardwareMap, telemetry);
        indexer = new Indexer(hardwareMap, telemetry);
        shooter = new Shooter(hardwareMap, telemetry);

        intake = new Intake(hardwareMap, telemetry);
        vision = new Vision(hardwareMap);

        telemetry.addLine("SuperOpMode initialized");
        telemetry.update();
    }

    @Override
    public void loop() {

        // Vision
        AprilTagDetection target = vision.getBestDetection();

        if (target != null) {
            // TODO: uncomment the below and make it build
            // drive.setPose(target.robotPose);
        }

        // Field-centric driving
        drive.driveFieldRelative(
                gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );

        // Intake toggle (press detection)
        if (gamepad1.a && !lastA) {
            intakeOn = !intakeOn;
        }

        lastA = gamepad1.a;

        if (intakeOn != lastIntakeOn) {
            if (intakeOn) {
                intake.startMotor().schedule();
                intake.startServos().schedule();
            } else {
                intake.stopMotor().schedule();
                intake.stopServos().schedule();
            }
            lastIntakeOn = intakeOn;
        }

        // Shooter toggle (press detection)
        if (gamepad1.right_bumper && !lastRightBumper) {
            shooterOn = !shooterOn;

            if (shooterOn) {
                shooter.shootAtRPM(TARGET_RPM).schedule();
            } else {
                shooter.stop().schedule();
            }
        }

        lastRightBumper = gamepad1.right_bumper;

        // Shooter readiness
        boolean shooterReady =
                shooterOn &&
                        shooter.isAtTargetVelocity();

        // Indexer: manual control OR automatic feeding
        boolean indexerOn = gamepad1.left_bumper || shooterReady;

        // Only ONE indexer command per loop
        if (indexerOn != indexerRunning) {
            (indexerOn ? indexer.forward() : indexer.stop()).schedule();
            indexerRunning = indexerOn;
        }

        CommandScheduler.getInstance().run();

        // Telemetry
        telemetry.addData("Drive Mode", "FIELD CENTRIC");

        telemetry.addData(
                "Heading",
                "%.1f degrees",
                drive.getHeadingDegrees()
        );

        telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
        telemetry.addData("Shooter", shooterOn ? "ON" : "OFF");
        telemetry.addData("Shooter Ready", shooterReady);
        telemetry.addData("Indexer", indexerOn ? "ON" : "OFF");

        telemetry.addData("Shooter At Target", shooter.isAtTargetVelocity());

        telemetry.addData("Pose", drive.getPose());

        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();

        intake.stopMotor().schedule();
        intake.stopServos().schedule();

        indexer.stop().schedule();
        shooter.stop().schedule();

        CommandScheduler.getInstance().run();
        CommandScheduler.getInstance().cancelAll();

        if (vision != null) {
            vision.close();
        }
    }
}
