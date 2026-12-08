package org.firstinspires.ftc.teamcode.mechanisms.Turret;

import static org.firstinspires.ftc.teamcode.mechanisms.Turret.TurretConstants.MIN_ANG;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.TurretConstants.MAX_ANG;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.TurretConstants.kP;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.TurretConstants.kD;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.TurretConstants.kF_chassis;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.TurretConstants.VEL_TOL;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

public class Turret {
    private Motor turretMotor;
    private MotorEx shooterMotor;

    private static final double TICKS_PER_RADIAN = (
        (TurretConstants.TICKS_PER_REV * TurretConstants.TURRET_GEAR_RATIO) / (2.0 * Math.PI)
    );

    private double targetVelocityTPS = 0;

    private double lastError = 0.0;
    private double targetAngleRad = 0.0;
    private double virtualDistanceInches = 0.0;

    public void init(HardwareMap hardwareMap) {
        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");
        shooterMotor.setRunMode(Motor.RunMode.VelocityControl);
        shooterMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setVeloCoefficients(1.1, 0, 0);
        // shooterMotor.setFeedforwardCoefficients();

        turretMotor = new Motor(hardwareMap, "turretMotor");
        turretMotor.resetEncoder();
        turretMotor.setRunMode(Motor.RunMode.PositionControl);
        turretMotor.setPositionCoefficient(0.05);  // tune this value
        turretMotor.setPositionTolerance(13.6);    // allowed error
        turretMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        // turretMotor.setInverted(true);

        while (!turretMotor.atTargetPosition())
            turretMotor.set(0.75);
        turretMotor.stopMotor();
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

        moveToAngle(desiredAngle, robotOmega);
    }

    public void moveToAngle(double desiredAngleRadians, double angVel) {
        targetAngleRad = Range.clip(desiredAngleRadians, MIN_ANG, MAX_ANG);

        double currentAngle = getCurrentAngleRadians();
        double error = angleWrap(targetAngleRad - currentAngle);
        double derivative = error - lastError;
        lastError = error;

        double power = (error * kP) + (derivative * kD) - (angVel * kF_chassis);
        turretMotor.set(Range.clip(power, -1.0, 1.0));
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
        double cpr = shooterMotor.getCPR();
        if (cpr <= 0) return;
        targetVelocityTPS = (Math.abs(rpm) * cpr / 60.0) * 11/10;
    }

    public void update() {
        if (targetVelocityTPS > 0) { shooterMotor.setVelocity(targetVelocityTPS); }
    }

    public double shooterRPM() {
        double cpr = shooterMotor.getCPR();
        if (cpr <= 0) return 0;
        return shooterMotor.getVelocity() / cpr * 60.0;
    }

    public boolean shooterAtTargetSpd() {
        if (targetVelocityTPS <= 0) return false;
        return Math.abs(Math.abs(shooterMotor.getVelocity()) - targetVelocityTPS) <= VEL_TOL;
    }

    public double shooterTargetRPM() {
        double cpr = shooterMotor.getCPR();
        if (cpr <= 0) return 0;
        return targetVelocityTPS / cpr / 60.0;
    }

    public double shooterMPower() {
        return shooterMotor.get();
    }

    public double shooterCPR() {
        return shooterMotor.getCPR();
    }

    public double shooterMaxTPS() { return shooterMotor.ACHIEVABLE_MAX_TICKS_PER_SECOND; }

    public void stopShooter() {
        targetVelocityTPS = 0;
        shooterMotor.stopMotor();
    }

    public double shooterVelocityTPS() {
        return Math.abs(shooterMotor.getVelocity());
    }
}