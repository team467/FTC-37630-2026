package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;

@TeleOp(name = "Shooter OpMode")
public class ShooterOpMode extends CommandOpMode {
    private Shooter shooter;

    @Override
    public void initialize() {
        shooter = new Shooter(hardwareMap, telemetry, null);
    }

    @Override
    public void run() {
        telemetry.update();

        super.run();
        if (gamepad1.dpad_down) {
            shooter.shootAtRPM(2200);
        } else if (gamepad1.dpad_up) {
            shooter.shootAtHive();
        }
        super.run();

    }
}
