
package org.firstinspires.ftc.teamcode.mechanisms;

import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.TARGET_RPM;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import org.firstinspires.ftc.teamcode.mechanisms.drive.DriveCommand;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.vision.Vision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp(name = "Orchestrator")
public class Orchestrator extends CommandOpMode {

    private final Drive drive = new Drive();
    private Indexer indexer;
    private final Shooter shooter = new Shooter();

    private Vision vision;
    private Intake intake;
    private Vision vision;

    private boolean intakeOn = false;
    private boolean lastA = false;

    private boolean shooterOn = false;
    private boolean lastRightBumper = false;

    private boolean indexerRunning = false;

    private static final double SHOOTER_TOLERANCE_RPM = 75;

    @Override
    public void initialize() {
        drive = new Drive();
        drive.init(hardwareMap);
        indexer = new Indexer(hardwareMap, telemetry);
        shooter.init(hardwareMap);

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
//            drive.setPose(target.robotPose);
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

        if (intakeOn) {
            intake.runMotor();
            intake.runServos();
        } else {
            intake.stopMotor();
            intake.stopServos();
        }

        // Shooter toggle (press detection)
        if (gamepad1.right_bumper) {
            shooterOn = !shooterOn;

            if (shooterOn) {
                shooter.shootAtRPM(TARGET_RPM);
            } else {
                shooter.stop();
            }
        }));

        // A: toggle intake
        driverOp.getGamepadButton(GamepadKeys.Button.A)
                .toggleWhenPressed(intake.start(), intake.stop());

        // Right bumper: toggle shooter
        driverOp.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .toggleWhenPressed(shooter.shootAtRPM(TARGET_RPM), shooter.stop());

        lastRightBumper = gamepad1.right_bumper;

        // Shooter readiness
        double currentRPM = shooter.getRPM();

        boolean shooterReady =
                shooterOn &&
                        Math.abs(currentRPM - TARGET_RPM) <= SHOOTER_TOLERANCE_RPM;

        // Indexer: manual control OR automatic feeding
        boolean indexerOn = gamepad1.left_bumper || shooterReady;

        // Only ONE indexer command per loop
        if (indexerOn != indexerRunning) {
            (indexerOn ? indexer.start() : indexer.stop()).schedule();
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

        telemetry.addData("Shooter RPM", "%.0f RPM", currentRPM);

        telemetry.addData(
                "Shooter Velocity",
                "%.0f ticks/sec",
                shooter.getVelocityTicksPerSecond()
        );

        telemetry.addData("Pose", drive.getPose());

    @Override
    public void run() {
        super.run();
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
        intake.stopMotor();
        intake.stopServos();
        indexer.stop().schedule();
        CommandScheduler.getInstance().run();
        CommandScheduler.getInstance().cancelAll();
        shooter.stop();
    }
}
