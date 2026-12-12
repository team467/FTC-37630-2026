
package org.firstinspires.ftc.teamcode.mechanisms;

import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.TARGET_RPM;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import org.firstinspires.ftc.teamcode.mechanisms.drive.DriveCommand;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.vision.Vision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp(name = "Orchestrator")
public class Orchestrator extends CommandOpMode {

    private Drive drive;
    private Indexer indexer;
    private Shooter shooter;
    private Intake intake;
    private Vision vision;

    private GamepadEx driverOp;

    @Override
    public void initialize() {
        drive = new Drive();
        drive.init(hardwareMap);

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

        // Indexer: runs while left bumper is held or once the shooter is up to speed
        new Trigger(() -> driverOp.getButton(GamepadKeys.Button.LEFT_BUMPER)
                || shooter.isAtTargetVelocity())
                .whenActive(indexer.start())
                .whenInactive(indexer.stop());
    }

    @Override
    public void run() {
        super.run();
        telemetry.update();
    }

    @Override
    public void end() {
        vision.close();
    }
}
