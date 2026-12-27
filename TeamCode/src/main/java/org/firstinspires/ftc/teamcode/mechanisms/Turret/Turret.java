package org.firstinspires.ftc.teamcode.mechanisms.Turret;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import java.util.function.DoubleSupplier;

public class Turret extends SubsystemBase {

    private MotorEx turretMotor;
    PIDFController positionPIDF = new PIDFController(kP, kI, kD, kF_Chassis);

    private static final double TICKS_PER_REV = 312;
    private static final double TURRET_GEAR_RATIO = 4.1;
    private static final double TICKS_PER_RADIAN = (TICKS_PER_REV * TURRET_GEAR_RATIO) / (2.0 * Math.PI);
    private static double kP = 0.8;
    private static double kF = 0.8;
    private static double kD = 0.05;
    private static double kI = 0;
    private static double kF_Chassis = 0.15;

    private double lastError = 0.0;
    private double integralSum;
    private double targetAngleRad = 0.0;
    private double virtualDistanceInches = 0.0;

    public void init(HardwareMap hardwareMap) {

        turretMotor = new MotorEx(hardwareMap, "turretMotor");
        turretMotor.resetEncoder();


        //turretMotor.setRunMode(MotorEx.RunMode.PositionControl);
        //turretMotor.setPositionCoefficient(0.05);
        //turretMotor.setPositionTolerance(5);

        turretMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.BRAKE);
    }

    public Command moveToAngle(DoubleSupplier angle) {
        return run(() -> {
            targetAngleRad = angle.getAsDouble();
            double power = positionPIDF.calculate(getCurrentAngleRadians(), targetAngleRad);
            turretMotor.set(Range.clip(power, -1.0, 1.0));
        });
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
