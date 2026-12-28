package org.firstinspires.ftc.teamcode.mechanisms.Turret;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

public class Turret extends SubsystemBase {
    private MotorEx turretMotor;
    PIDFController positionPIDF = new PIDFController(kP, kI, kD, kF_Chassis);
    private static final double TICKS_PER_REV = 360;
    private static final double TURRET_GEAR_RATIO = 4.1;
    private static final double TICKS_PER_RADIAN = (TICKS_PER_REV * TURRET_GEAR_RATIO) / (2.0 * Math.PI);
    public static double kP = 0.8;
    public static double kD = 0.05;
    public static double kI = 0;
    public static double kF_Chassis = 0.15;

    private double lastError = 0.0;
    private double targetAngleRad = 0.0;
    private double virtualDistanceInches = 0.0;
    public void init() {
        turretMotor = new MotorEx(hardwareMap, "turretMotor");
        turretMotor.resetEncoder();
        turretMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.BRAKE);

    }


    public void moveToAngle(double angle) {
        double currentAngle = getCurrentAngleRadians();
        double power = positionPIDF.calculate(currentAngle, angle);
        turretMotor.set(Range.clip(power, -1.0, 1.0));
    }
    public boolean isAtTarget(double toleranceDegrees) {
        double error = Math.abs(angleWrap(targetAngleRad - getCurrentAngleRadians()));
        return error <= Math.toRadians(toleranceDegrees);
    }

    public double getCurrentAngleRadians() {
        return turretMotor.getCurrentPosition() / TICKS_PER_RADIAN;
    }

    private double angleWrap(double angle) {
        while (angle > Math.PI) angle -= 2.0 * Math.PI;
        while (angle < -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }

}
