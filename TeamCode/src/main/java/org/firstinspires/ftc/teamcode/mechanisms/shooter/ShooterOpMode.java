package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.TARGET_RPM;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

@TeleOp(name = "Shooter OpMode")
public class ShooterOpMode extends CommandOpMode {

    private Shooter shooter;
    private GamepadEx driverOp;

    @Override
    public void initialize() {
        shooter = new Shooter(hardwareMap, telemetry);
        driverOp = new GamepadEx(gamepad1);

        // Press right bumper to spin up, release to stop
        driverOp.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(shooter.shootAtRPM(TARGET_RPM))
                .whenReleased(shooter.stop());
    }

    @Override
    public void run() {
        super.run();
        telemetry.update();
    }
}
