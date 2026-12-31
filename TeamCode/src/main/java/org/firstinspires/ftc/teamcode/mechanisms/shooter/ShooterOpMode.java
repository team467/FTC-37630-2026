package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;

import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.TARGET_RPM;

@TeleOp(name = "Shooter OpMode")
public class ShooterOpMode extends CommandOpMode {
    private Drive drive;
    private Shooter shooter;
    private GamepadEx driver;

    @Override
    public void initialize() {
        drive = new Drive();
        drive.init(hardwareMap, telemetry);
        shooter = new Shooter(hardwareMap, telemetry, drive);
        driver = new GamepadEx(gamepad1);

        drive.setDefaultCommand(drive.driveFieldRelative(
                () -> gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> gamepad1.right_stick_x));

        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(shooter.shootAtRPM(TARGET_RPM))
                .whenReleased(shooter.stop());

        driver.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                .whenPressed(shooter.shootAtHive())
                .whenReleased(shooter.stop());

        schedule(new RunCommand(telemetry::update));
    }

    @Override
    public void run() {
        super.run();
    }
}
