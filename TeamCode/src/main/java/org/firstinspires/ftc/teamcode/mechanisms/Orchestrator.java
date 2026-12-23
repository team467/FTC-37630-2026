package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret;
import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.vision.Vision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp(name = "Orchestrator")
public class Orchestrator extends CommandOpMode {

    private static final double TARGET_RPM = 25;
    private static final double RPM_TOLERANCE = TARGET_RPM * 0.15;
    private static final double AIM_TOLERANCE = Math.toRadians(3);
    private static final double MAX_TURRET_ANGLE = Math.toRadians(90);
    private static final boolean CAMERA_ON_TURRET = true; // false if the camera is on the robot body

    private Drive drive;
    private Turret turret;
    private Vision vision;

    private boolean tagVisible = false;
    private long lastFrameTime = 0;
    private double turretTargetAngle = 0;
    private double turretTargetRPM = 0;

    @Override
    public void initialize() {
        drive = new Drive();
        drive.init(hardwareMap, telemetry);

        turret = new Turret();
        turret.init();

        Intake intake = new Intake(hardwareMap, telemetry);
        Indexer indexer = new Indexer(hardwareMap, telemetry);
        vision = new Vision(hardwareMap);

        GamepadEx driver = new GamepadEx(gamepad1);

        drive.setDefaultCommand(Commands.runEnd(
                () -> drive.driveFieldRelative(
                        (double) gamepad1.left_stick_y,
                        (double) -gamepad1.left_stick_x,
                        (double) gamepad1.right_stick_x
                ),
                drive::stop,
                drive
        ));

        driver.getGamepadButton(GamepadKeys.Button.A)
                .toggleWhenPressed(intake.startMotor(), intake.stopMotor());

        driver.getGamepadButton(GamepadKeys.Button.B)
                .toggleWhenPressed(intake.startServos(), intake.stopServos());

        // The turret always aims at the closest tag
        turret.setDefaultCommand(turret.moveToAngle(this::getTurretAngle));

        // Hold right bumper: spin the shooter (the turret keeps aiming)
        // stopShooter() never ends, so the timeout lets the turret go back to aiming
        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenHeld(Commands.runEnd(
                        () -> {
                            turretTargetRPM = TARGET_RPM;
                            turret.shootAtRPM(TARGET_RPM);
                        },
                        () -> turretTargetRPM = 0
                ))
                .whenReleased(turret.stopShooter().withTimeout(50));

        // The indexer feeds by itself when the turret is ready, or while left bumper is held
        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .or(new Trigger(this::isReadyToShoot))
                .whenActive(indexer.forward())
                .whenInactive(indexer.stop());
    }

    // Angle to the closest tag, or the last angle if no tag is visible
    private double getTurretAngle() {
        AprilTagDetection tag = vision.getBestDetection();
        tagVisible = tag != null;

        // Only change the angle when the camera has a new picture
        if (tagVisible && tag.frameAcquisitionNanoTime != lastFrameTime) {
            lastFrameTime = tag.frameAcquisitionNanoTime;
            turretTargetAngle = Math.toRadians(tag.ftcPose.bearing);
            if (CAMERA_ON_TURRET) {
                turretTargetAngle += turret.getCurrentAngleRadians();
            }
        }

        return Range.clip(turretTargetAngle, -MAX_TURRET_ANGLE, MAX_TURRET_ANGLE);
    }

    private boolean isAimed() {
        return tagVisible
                && Math.abs(turretTargetAngle - turret.getCurrentAngleRadians()) <= AIM_TOLERANCE;
    }

    private boolean isReadyToShoot() {
        return isAimed()
                && turretTargetRPM > 0
                && Math.abs(Math.abs(turret.getRPM()) - turretTargetRPM) <= RPM_TOLERANCE;
    }

    @Override
    public void run() {
        super.run();
        telemetry.addData("Heading", drive.getHeadingDegrees());
        telemetry.addData("Turret Aimed", isAimed());
        telemetry.addData("Shooter RPM", turret.getRPM());
        telemetry.update();
    }

    @Override
    public void end() {
        if (turret != null) {
            turretTargetRPM = 0;
            turret.stopShooter();
        }
        if (vision != null) {
            vision.close();
        }
    }
}
