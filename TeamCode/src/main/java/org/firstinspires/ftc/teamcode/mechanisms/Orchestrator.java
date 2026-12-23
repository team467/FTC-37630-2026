package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret;
import org.firstinspires.ftc.teamcode.mechanisms.Turret.TurretConstants;
import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.vision.Vision;

@TeleOp(name = "Orchestrator")
public class Orchestrator extends CommandOpMode {

    private Drive drive;
    private Turret turret;
    private Vision vision;

    @Override
    public void initialize() {
        drive = new Drive();
        drive.init(hardwareMap, telemetry);

        turret = new Turret();
        turret.init(hardwareMap);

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
        turret.setDefaultCommand(turret.aim(vision));

        // Hold right bumper: keep aiming and spin up the shooter
        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenHeld(turret.aimAndShoot(vision, TurretConstants.TARGET_RPM));

        // The indexer feeds by itself when the turret is ready, or while left bumper is held
        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .or(new Trigger(turret::isReadyToShoot))
                .whenActive(indexer.forward())
                .whenInactive(indexer.stop());
    }

    @Override
    public void run() {
        super.run();
        telemetry.addData("Heading", drive.getHeadingDegrees());
        telemetry.addData("Tag Visible", turret.isTagVisible());
        telemetry.addData("Turret Aimed", turret.isAimed());
        telemetry.addData("Shooter RPM", turret.getRPM());
        telemetry.addData("Shooter At Speed", turret.isAtTargetVelocity());
        telemetry.update();
    }

    @Override
    public void end() {
        if (turret != null) {
            turret.stopShooter();
        }
        if (vision != null) {
            vision.close();
        }
    }
}
