package org.firstinspires.ftc.teamcode.mechanisms.turret;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;

@TeleOp(name = "TurretOpMode")
public class TurretOpMode extends CommandOpMode {
    private Drive drive;
    private Turret turret;

    @Override
    public void initialize() {
        super.init();
        drive = new Drive();
        drive.init(hardwareMap, telemetry);
        turret = new Turret(hardwareMap, drive::getPose, telemetry);
    }

    @Override
    public void run() {
        super.run();
        if (gamepad1.dpad_left) {
            turret.moveToAngle(() -> 1.5);
        } else if (gamepad1.dpad_right) {
            turret.moveToAngle(() -> -1.5);
        } else if (gamepad1.dpad_down) {
            turret.aimToHive();
        }
    }

}
