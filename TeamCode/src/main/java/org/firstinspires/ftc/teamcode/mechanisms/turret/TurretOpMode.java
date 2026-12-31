package org.firstinspires.ftc.teamcode.mechanisms.turret;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;

import static org.firstinspires.ftc.teamcode.mechanisms.turret.TurretConstants.TURRET_ANGLE_LIMIT;

@TeleOp(name = "TurretOpMode")
public class TurretOpMode extends CommandOpMode {
    private Drive drive;
    private Turret turret;
    private GamepadEx driver;

    @Override
    public void initialize() {
        drive = new Drive();
        drive.init(hardwareMap, telemetry);
        turret = new Turret(hardwareMap, drive::getPose, telemetry);
        driver = new GamepadEx(gamepad1);

        drive.setDefaultCommand(drive.driveFieldRelative(
                () -> gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> gamepad1.right_stick_x));

        turret.setDefaultCommand(turret.aimToHive());

        driver.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(turret.moveToAngle(() -> TURRET_ANGLE_LIMIT))
                .whenReleased(turret.aimToHive());

        driver.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(turret.moveToAngle(() -> -TURRET_ANGLE_LIMIT))
                .whenReleased(turret.aimToHive());

        driver.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(turret.aimToHive());
    }

    @Override
    public void run() {
        super.run();
        telemetry.update();
    }
}
