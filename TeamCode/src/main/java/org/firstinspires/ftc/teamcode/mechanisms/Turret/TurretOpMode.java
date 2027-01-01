package org.firstinspires.ftc.teamcode.mechanisms.Turret;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;


@TeleOp(name = "Turret OpMode")
public class TurretOpMode extends CommandOpMode {
    private MotorEx turretMotor;
    PIDFController positionPIDF = new PIDFController(0.8, 0, 0.05, 0.15);
    private static final double TICKS_PER_REV = 537.7;
    private static final double TURRET_GEAR_RATIO = 4.1;
    public double getCurrentAngleRadians() {
        return turretMotor.getCurrentPosition() / TICKS_PER_RADIAN;
    }
    private static final double TICKS_PER_RADIAN = (TICKS_PER_REV * TURRET_GEAR_RATIO) / (2.0 * Math.PI);
    public void moveToAngle(double angle) {
        double currentAngle = getCurrentAngleRadians();
        double power = positionPIDF.calculate( getCurrentAngleRadians(), angle);
        turretMotor.set(Range.clip(power, -1.0, 1.0));
    }

    public void initialize(){
        turretMotor = new MotorEx(hardwareMap, "turretMotor");
        turretMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.BRAKE);
        turretMotor.resetEncoder();
        telemetry.addData("Current","Turret Ready");
        telemetry.update();
    }


    @Override
    public void run() {
        super.run();
            if (gamepad1.dpad_left) {
                moveToAngle(1.5);
            } else if (gamepad1.dpad_right) {
                moveToAngle(-1.5);
            }else {
                turretMotor.resetEncoder();
            }
        }

    }

