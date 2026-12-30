package org.firstinspires.ftc.teamcode.mechanisms.Turret;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import java.util.function.DoubleSupplier;

import java.util.function.Supplier;

public class Turret extends SubsystemBase {

    private MotorEx turretMotor;
    PIDFController positionPIDF = new PIDFController(kP, kI, kD, kF_Chassis);
    private MotorEx shooterMotor;
    private double targetVelocityTPS = 0;
    private static final double VELOCITY_TOLERANCE = 75;

    private static final double CAMERA_OFFSET_X = 0.0;
    private static final double CAMERA_OFFSET_Y = 0.0;

    private static final double TICKS_PER_REV = 312;
    private static final double TURRET_GEAR_RATIO = 4.1;
    private static final double TICKS_PER_RADIAN = (TICKS_PER_REV * TURRET_GEAR_RATIO) / (2.0 * Math.PI);
    private static final double kP = 0.8;
    private static final double kD = 0.05;
    private static final double kI = 0;
    private static final double kF_Chassis = 0.15;

    private double targetAngleRad = 0.0;

    public void init() { init(hardwareMap); }

    public void init(HardwareMap hardwareMap) {
        turretMotor = new MotorEx(hardwareMap, "turretMotor");
        turretMotor.resetEncoder();

        turretMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.BRAKE);
        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");

        shooterMotor.setRunMode(MotorEx.RunMode.VelocityControl);
        shooterMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.FLOAT);
        shooterMotor.setVeloCoefficients(1.1, 0, 0);
    }
    public Command shoot(double robotX, double robotY, double robotHeading, double hiveX, double hiveY) {

        return run(() -> {
            double angle = Math.atan2(hiveY - robotY, hiveX - robotX);
            moveToAngle(angle);

            double distance = Math.sqrt(Math.pow(robotX - hiveX, 2) + Math.pow(robotY - hiveY, 2));
            shoot(distance);
        });
    }

    public Command shoot(
        Supplier<Double> robotX, Supplier<Double> robotY,
        Supplier<Double> hiveX, Supplier<Double> hiveY
    ) {

        return run(() -> {
            double angle = Math.atan2(hiveY.get() - robotY.get(), hiveX.get() - robotX.get());
            moveToAngle(angle);

            double distance = Math.sqrt(
                Math.pow(robotX.get() - hiveX.get(), 2) + Math.pow(robotY.get() - hiveY.get(), 2)
            );
            shoot(distance);
        });
    }

    private void shoot(double distance) {
        double rpm = distance;
        setVelocityRPM(rpm);
    }

    public Command moveToAngle(DoubleSupplier angle) {
        return run(() -> moveToAngle(angle.getAsDouble()));
    }

    public void moveToAngle(double angle) {
        targetAngleRad = angle;
        double error = angleWrap(angle - getCurrentAngleRadians());
        double power = positionPIDF.calculate(-error, 0);
        turretMotor.set(Range.clip(power, -1.0, 1.0));
    }

    public boolean isAtTarget(double toleranceDegrees) {
        double error = Math.abs(angleWrap(targetAngleRad - getCurrentAngleRadians()));
        return error <= Math.toRadians(toleranceDegrees);
    }

    public double autoAim(double robotX, double robotY, double robotHeading,
                          double hiveX, double hiveY) {
        if (!Double.isFinite(robotX) ||
                !Double.isFinite(robotY) ||
                !Double.isFinite(robotHeading) ||
                !Double.isFinite(hiveX) ||
                !Double.isFinite(hiveY)) {
            return Double.NaN;
        }

        double cos = Math.cos(robotHeading);
        double sin = Math.sin(robotHeading);

        double cameraX = robotX +
                CAMERA_OFFSET_X * cos - CAMERA_OFFSET_Y * sin;
        double cameraY = robotY +
                CAMERA_OFFSET_X * sin + CAMERA_OFFSET_Y * cos;

        double dx = hiveX - cameraX;
        double dy = hiveY - cameraY;

        if (dx == 0.0 && dy == 0.0) {
            return 0;
        }

        return angleWrap(Math.atan2(dy, dx) - robotHeading);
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