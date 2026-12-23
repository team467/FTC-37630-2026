package org.firstinspires.ftc.teamcode.mechanisms.Turret;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import java.util.function.DoubleSupplier;

public class Turret extends SubsystemBase {

    private MotorEx turretMotor;
    PIDFController positionPIDF = new PIDFController(kP, kI, kD, kF_Chassis);
    private MotorEx shooterMotor;
    private double targetVelocityTPS = 0;
    private static final double VELOCITY_TOLERANCE = 75;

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

    public void init() {

        turretMotor = new MotorEx(hardwareMap, "turretMotor");
        turretMotor.resetEncoder();


        //turretMotor.setRunMode(MotorEx.RunMode.PositionControl);
        //turretMotor.setPositionCoefficient(0.05);
        //turretMotor.setPositionTolerance(5);

        turretMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.BRAKE);
        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");

        shooterMotor.setRunMode(MotorEx.RunMode.VelocityControl);
        shooterMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.FLOAT);
        shooterMotor.setVeloCoefficients(1.1, 0, 0);
    }
    public Command shoot(double robotX, double robotY, double robotHeading, double hiveX, double hiveY) {

        return run(() -> {
            double angle = Math.atan2(hiveY - robotY, hiveX - robotX);
            double power = positionPIDF.calculate(getCurrentAngleRadians(), angle);
            turretMotor.set(Range.clip(power, -1.0, 1.0));

            double distance = Math.sqrt(Math.pow(robotX - hiveX, 2) + Math.pow(robotY - hiveY, 2));
            shoot(distance);
        });
    }

    private void shoot(double distance) {
        double rpm = distance;
        setVelocityRPM(rpm);
    }

    public Command moveToAngle(DoubleSupplier angle) {
        return run(() -> {
            double currentAngle = getCurrentAngleRadians();
            double power = positionPIDF.calculate(currentAngle, angle.getAsDouble());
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

    public void shootAtRPM(double rpm) {
        setVelocityRPM(rpm);
    }
    public void setVelocityRPM(double rpm) {
        double cpr = shooterMotor.getCPR();

        shooterMotor.setVelocity((Math.abs(rpm) * cpr / 60.0) * 11/10);
    }

    public double getRPM() {
        double cpr = shooterMotor.getCPR();

        return shooterMotor.getVelocity() / cpr * 60.0;

    }

    public boolean isAtTargetVelocity() {
        if (targetVelocityTPS <= 0) return false;

        return Math.abs(
                Math.abs(shooterMotor.getVelocity()) - targetVelocityTPS
        ) <= VELOCITY_TOLERANCE;
    }

    public double getTargetRPM() {
        double cpr = shooterMotor.getCPR();

        return targetVelocityTPS / cpr * 60.0;

    }
    public Command stopShooter() {

        return run(() -> {
            targetVelocityTPS = 0;
            shooterMotor.stopMotor();
        });
        
    }
}