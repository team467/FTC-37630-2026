package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.TARGET_RPM;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Shooter OpMode")
public class ShooterOpMode extends LinearOpMode {

    @Override
    public void runOpMode() {

        Shooter shooter = new Shooter();
        shooter.init(hardwareMap);

        telemetry.addLine("Shooter initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            if (gamepad1.right_bumper) {
                shooter.setVelocityRPM(TARGET_RPM);
                shooter.update();
            } else {
                shooter.stop();
            }
        }
    }
}