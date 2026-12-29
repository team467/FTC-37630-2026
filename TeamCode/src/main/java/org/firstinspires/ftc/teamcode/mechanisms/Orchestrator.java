package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.Command;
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

@TeleOp(name = "Orchestrator")
public class Orchestrator extends CommandOpMode {

    private static final double TARGET_RPM = 25;
    private static final double RPM_TOLERANCE = 75;

    private Drive drive;
    private Turret turret;
    private Vision vision;

    private double turretTargetRPM = 0;

    @Override
    public void initialize() {
        drive = new Drive();
        drive.init(hardwareMap, telemetry);

        turret = new Turret();
        turret.init();

        Intake intake = new Intake(hardwareMap, telemetry);
        Indexer indexer = new Indexer(hardwareMap, telemetry);
        vision = new Vision(hardwareMap, drive::setPose);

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

        Command turretOn = Commands.startEnd(
                () -> {
                    turretTargetRPM = TARGET_RPM;
                    turret.shootAtRPM(TARGET_RPM);
                },
                () -> {
                    turretTargetRPM = 0;
                    turret.stopShooter();
                }
        );
        Command turretOff = Commands.runOnce(() -> {
            turretTargetRPM = 0;
            turret.stopShooter();
        });
        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .toggleWhenPressed(turretOn, turretOff);

        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .or(new Trigger(this::isTurretAtTarget))
                .whenActive(indexer.forward())
                .whenInactive(indexer.stop());
    }

    private boolean isTurretAtTarget() {
        return turretTargetRPM > 0
                && Math.abs(Math.abs(turret.getRPM()) - turretTargetRPM) <= RPM_TOLERANCE;
    }

    @Override
    public void run() {
        super.run();
        if (vision != null) {
            vision.update();
        }
        telemetry.addData("Heading", drive.getHeadingDegrees());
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
