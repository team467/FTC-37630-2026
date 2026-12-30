package org.firstinspires.ftc.teamcode.mechanisms.Turret;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import com.seattlesolvers.solverslib.geometry.Pose2d;
import com.pedropathing.math.Pose;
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

    private static final double TICKS_PER_REV = 537.7;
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
    public Command shoot(
        double robotX, double robotY,
        double hiveX, double hiveY
    ) { return run(() -> {
        double angle = Math.atan2(hiveY - robotY, hiveX - robotX);
        moveToAngle(angle);

        double distance = Math.sqrt(Math.pow(robotX - hiveX, 2) + Math.pow(robotY - hiveY, 2));
        shoot(distance);
    });}

    public Command shoot(
        double robotX, double robotY,
        Supplier<Double> hiveX, Supplier<Double> hiveY
    ) { return run(() -> {
        moveToAngle(Math.atan2(hiveY.get() - robotY, hiveX.get() - robotX));

        shoot(Math.sqrt(Math.pow(robotX - hiveX.get(), 2) + Math.pow(robotY - hiveY.get(), 2)));
    });}

    public Command shoot(Supplier<Pose> robotPose, double hiveX, Supplier<Double> hiveY) {
        return run(() -> {
            Pose robot = robotPose.get();
            double y = hiveY.get();
            moveToAngle(autoAim(robot.x(), robot.y(), robot.heading(), hiveX, y));
            shoot(Math.hypot(hiveX - robot.x(), y - robot.y()));
        });
    }

    private void shoot(double distance) { double rpm = distance; setVelocityRPM(rpm); }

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

    public boolean canSee(byte cell, Drive drive) {
        Pose2d pose = drive.getPose();
        return canSee(cell, pose.getX(), pose.getY(), drive.getHeadingRadians());
    }

    public boolean canSee(byte cell, double robotX, double robotY, double heading) {
    /* Checks whether the robot could effectively shoot at a given cell (assuming that the given
    cell is upwards-facing):
        1: Audience-side Red Cell
        2: Scoring-side Red Cell
        3: Audience-side Blue Cell
        4: Scoring-side Blue Cell
    */
        double x = robotX + 3.137269 * Math.cos(heading);
        double y = robotY + 3.137269 * Math.sin(heading);
        if (cell == 2) { y = 141.5 - y; }
        if (cell == 3) { x = 141.5 - x; }
        if (cell == 4) { y = 141.5 - y; x = 141.5 - x; }
        if (x < 49.2) { return (y <= ((23 * x)/191) + (double) (16695/382)); }
        else if (x <= 66.4) { return (y <= 49.4); }
        else { return (y <= ((-23 * x)/(191)) + (double) (110063 / 1910)); }
    }

    private double angleWrap(double angle) {
        while (angle > Math.PI) angle -= 2.0 * Math.PI;
        while (angle < -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }

    public void shootAtRPM(double rpm) { setVelocityRPM(rpm); }
    public void setVelocityRPM(double rpm) {
        targetVelocityTPS = (Math.abs(rpm) * shooterMotor.getCPR() / 60.0) * 11/10;
        shooterMotor.setVelocity(targetVelocityTPS);
    }

    public double getRPM() {
        return shooterMotor.getVelocity() / shooterMotor.getCPR() * 60.0;
    }

    public boolean isAtTargetVelocity() {
        if (targetVelocityTPS <= 0) return false;

        return Math.abs(
            Math.abs(shooterMotor.getVelocity()) - targetVelocityTPS
        ) <= VELOCITY_TOLERANCE;
    }

    public double getTargetRPM() { return targetVelocityTPS / shooterMotor.getCPR() * 60.0; }

    public Command stopShooter() { return run(() -> {
        targetVelocityTPS = 0;
        shooterMotor.stopMotor();
    }); }
}