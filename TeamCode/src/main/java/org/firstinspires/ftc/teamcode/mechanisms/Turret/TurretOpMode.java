package org.firstinspires.ftc.teamcode.mechanisms.Turret;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;


@TeleOp(name = "Turret OpMode")
public class TurretOpMode extends LinearOpMode {
    private MotorEx turretMotor;
    private static double kP = 0.8;
    private static double kF = 0.8;
    private static double kD = 0.05;
    private static double kI = 0;
    private static double kF_Chassis = 0.15;
    private static final double TICKS_PER_REV = 312;
    private static final double TURRET_GEAR_RATIO = 4.1;
    public double getCurrentAngleRadians() {
        return turretMotor.getCurrentPosition() / TICKS_PER_RADIAN;
    }
    double currentAngle = getCurrentAngleRadians();
    private static final double TICKS_PER_RADIAN = (TICKS_PER_REV * TURRET_GEAR_RATIO) / (2.0 * Math.PI);
    PIDFController positionPIDF = new PIDFController(kP, kI, kD, kF_Chassis);
    public void moveToAngle(double angle) {
        double power = positionPIDF.calculate(currentAngle, angle);
        turretMotor.set(Range.clip(power, -1.0, 1.0));
    }

    @Override
    public void runOpMode() {
        PIDFController positionPIDF = new PIDFController(kP, kI, kD, kF_Chassis);
        turretMotor = new MotorEx(hardwareMap, "turretMotor");
        turretMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.BRAKE);
        turretMotor.resetEncoder();
        telemetry.addData("Current","Turret Ready");
        telemetry.update();
    }


    @Override
    public void waitForStart() {
        super.waitForStart();


        while (opModeIsActive()) {
            if (gamepad1.dpad_left) {
                turretMotor.set(0.5);
            } else if (gamepad1.dpad_right) {
                turretMotor.set(-0.5);
            }else {
                turretMotor.resetEncoder();
            }
        }

    }
}
