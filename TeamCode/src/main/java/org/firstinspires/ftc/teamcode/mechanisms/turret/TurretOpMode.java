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

    private MotorEx turretMotor;
    PIDFController positionPIDF = new PIDFController(0.1, 0, 0, 0);
    private static final double TICKS_PER_REV = 312;
    private static final double TURRET_GEAR_RATIO = 4.1;

    public double getCurrentAngleRadians() {
        return turretMotor.getCurrentPosition() / TICKS_PER_RADIAN;
    }

    private static final double TICKS_PER_RADIAN = (TICKS_PER_REV * TURRET_GEAR_RATIO) / (2.0 * Math.PI);

    public void moveToAngle(double angle) {
        double currentAngle = getCurrentAngleRadians();
        double power = positionPIDF.calculate(getCurrentAngleRadians(), angle);
        turretMotor.set(Range.clip(power, -1.0, 1.0));
    }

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
