package org.firstinspires.ftc.teamcode.mechanisms.Turret;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.teamcode.mechanisms.vision.Vision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

public class Turret extends SubsystemBase {

    private MotorEx turretMotor;
    // F is 0 because it would push the turret off target whenever the angle isn't 0
    PIDFController positionPIDF = new PIDFController(kP, kI, kD, 0);
    private MotorEx shooterMotor;
    private double targetRPM = 0;
    private boolean tagVisible = false;
    private long lastFrameTime = 0;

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
        turretMotor.setInverted(TurretConstants.TURRET_INVERTED);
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

    // Keeps the turret pointed at the closest tag
    public Command aim(Vision vision) {
        return run(() -> aimAtTag(vision));
    }

    // Keeps aiming while the shooter wheel spins, then stops the wheel when the command ends
    public Command aimAndShoot(Vision vision, double rpm) {
        return runEnd(
                () -> {
                    aimAtTag(vision);
                    shootAtRPM(rpm);
                },
                this::stopShooter
        );
    }

    private void aimAtTag(Vision vision) {
        AprilTagDetection tag = vision.getBestDetection();
        tagVisible = tag != null;

        // Only pick a new target when the camera has a new picture
        if (tagVisible && tag.frameAcquisitionNanoTime != lastFrameTime) {
            lastFrameTime = tag.frameAcquisitionNanoTime;
            targetAngleRad = Math.toRadians(tag.ftcPose.bearing);

            if (TurretConstants.CAMERA_ON_TURRET) {
                targetAngleRad += getCurrentAngleRadians();
            }
        }

        // With no tag, this holds the last target
        moveToAngle(targetAngleRad);
    }

    public boolean isTagVisible() {
        return tagVisible;
    }

    public boolean isAimed() {
        return tagVisible && isAtTarget(TurretConstants.AIM_TOLERANCE_DEGREES);
    }

    public boolean isReadyToShoot() {
        return isAimed() && isAtTargetVelocity();
    }

    public Command shoot(double robotX, double robotY, double robotHeading, double hiveX, double hiveY) {

        return run(() -> {
            double angle = Math.atan2(hiveY - robotY, hiveX - robotX);
            moveToAngle(angle);

            double distance = Math.sqrt(Math.pow(robotX - hiveX, 2) + Math.pow(robotY - hiveY, 2));
            shoot(distance);
        });
    }

    private void shoot(double distance) {
        double rpm = distance;
        setVelocityRPM(rpm);
    }

    private void moveToAngle(double angle) {
        double currentAngle = getCurrentAngleRadians();
        double maxAngle = Math.toRadians(TurretConstants.MAX_TURRET_ANGLE_DEGREES);
        double safeAngle = Range.clip(angle, -maxAngle, maxAngle);
        double power = positionPIDF.calculate(currentAngle, safeAngle);
        turretMotor.set(Range.clip(power, -TurretConstants.MAX_TURRET_POWER, TurretConstants.MAX_TURRET_POWER));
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
        targetRPM = Math.abs(rpm);
        double cpr = shooterMotor.getCPR();

        shooterMotor.setVelocity((Math.abs(rpm) * cpr / 60.0) * 11/10);
    }

    public double getRPM() {
        double cpr = shooterMotor.getCPR();

        return shooterMotor.getVelocity() / cpr * 60.0;

    }

    public boolean isAtTargetVelocity() {
        if (targetRPM == 0) return false;

        double error = Math.abs(Math.abs(getRPM()) - targetRPM);
        return error <= targetRPM * TurretConstants.RPM_TOLERANCE_PERCENT;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public void stopShooter() {
        targetRPM = 0;
        shooterMotor.stopMotor();
    }
}