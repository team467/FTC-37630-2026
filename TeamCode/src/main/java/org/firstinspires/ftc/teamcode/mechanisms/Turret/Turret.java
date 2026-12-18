package org.firstinspires.ftc.teamcode.mechanisms.Turret;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

public class Turret {
    private MotorEx turretMotor;
    private MotorEx shooterMotor;
    private double targetVelocityTPS = 0;
    private static final double VELOCITY_TOLERANCE = 75;

    private static final double TICKS_PER_REV = 312;
    private static final double TURRET_GEAR_RATIO = 4.1;
    private static final double TICKS_PER_RADIAN = (TICKS_PER_REV * TURRET_GEAR_RATIO) / (2.0 * Math.PI);

    private static final double MIN_ANGLE_RAD = Math.toRadians(-135);
    private static final double MAX_ANGLE_RAD = Math.toRadians(135);

    private double targetAngleRad = 0.0;
    private double virtualDistanceInches = 0.0;

    public void init() {
        turretMotor = new MotorEx(hardwareMap, "turretMotor");
        turretMotor.resetEncoder();

        turretMotor.setRunMode(MotorEx.RunMode.PositionControl);
        turretMotor.setPositionCoefficient(0.05);
        turretMotor.setPositionTolerance(5);
        turretMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.BRAKE);

        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");
        shooterMotor.setRunMode(MotorEx.RunMode.VelocityControl);
        shooterMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.FLOAT);
        shooterMotor.setVeloCoefficients(1.1, 0, 0);
    }

    public void aimAtFieldTarget(double robotX, double robotY, double robotHeading,
                                 double robotVx, double robotVy, double robotOmega,
                                 double targetX, double targetY, double shotSpeed) {
        double distance = Math.hypot(targetX - robotX, targetY - robotY);
        double timeOfFlight = (shotSpeed > 0) ? (distance / shotSpeed) : 0.0;

        double virtualX = targetX - (robotVx * timeOfFlight);
        double virtualY = targetY - (robotVy * timeOfFlight);

        virtualDistanceInches = Math.hypot(virtualX - robotX, virtualY - robotY);

        double fieldAngle = Math.atan2(virtualY - robotY, virtualX - robotX);
        double desiredAngle = angleWrap(fieldAngle - robotHeading);

        moveToAngle(desiredAngle);
    }

    public void moveToAngle(double desiredAngleRadians) {
        targetAngleRad = Range.clip(desiredAngleRadians, MIN_ANGLE_RAD, MAX_ANGLE_RAD);

        int targetTicks = (int) Math.round(targetAngleRad * TICKS_PER_RADIAN);

        turretMotor.setTargetPosition(targetTicks);
        turretMotor.set(0.75);
    }

    public boolean isAtTarget(double toleranceDegrees) {
        double error = Math.abs(angleWrap(targetAngleRad - getCurrentAngleRadians()));
        return error <= Math.toRadians(toleranceDegrees);
    }

    public double getCurrentAngleRadians() {
        return turretMotor.getCurrentPosition() / TICKS_PER_RADIAN;
    }

    public double getVirtualDistance() {
        return virtualDistanceInches;
    }

    public void stopTurret() {
        turretMotor.stopMotor();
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
        if (cpr <= 0) return;
        targetVelocityTPS = (Math.abs(rpm) * cpr / 60.0) * 11 / 10;
    }

    public void update() {
        if (targetVelocityTPS > 0) {
            shooterMotor.setVelocity(targetVelocityTPS);
        }
    }

    public double getRPM() {
        double cpr = shooterMotor.getCPR();
        if (cpr <= 0) return 0;
        return shooterMotor.getVelocity() / cpr * 60.0;
    }

    public boolean isAtTargetVelocity() {
        if (targetVelocityTPS <= 0) return false;
        return Math.abs(Math.abs(shooterMotor.getVelocity()) - targetVelocityTPS) <= VELOCITY_TOLERANCE;
    }

    public double getTargetRPM() {
        double cpr = shooterMotor.getCPR();
        if (cpr <= 0) return 0;
        return (targetVelocityTPS / cpr) * 60.0;
    }

    public double getMotorPower() {
        return shooterMotor.get();
    }

    public double getCPR() {
        return shooterMotor.getCPR();
    }

    public double getMaxTicksPerSecond() {
        return shooterMotor.ACHIEVABLE_MAX_TICKS_PER_SECOND;
    }

    public void stopshooter() {
        targetVelocityTPS = 0;
        shooterMotor.stopMotor();
    }

    public double getVelocityTicksPerSecond() {
        return Math.abs(shooterMotor.getVelocity());
    }
}