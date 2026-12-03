package org.firstinspires.ftc.teamcode.mechanisms.Turret;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

public class Turret {
    private Motor turretMotor;
    private MotorEx shooterMotor;

    private static final double TPRAD = (
        (TurretConstants.TICKS_PER_REV * TurretConstants.TURRET_GEAR_RATIO) / (2.0 * Math.PI)
    );
    private static final double MIN_ANG = TurretConstants.MIN_ANGLE_RAD;
    private static final double MAX_ANG = TurretConstants.MAX_ANGLE_RAD;
    private static final double kP = TurretConstants.kP;
    private static final double kD = TurretConstants.kD;
    private static final double kF_chassis = TurretConstants.kF_chassis;
    private static final double velTol = TurretConstants.VELOCITY_TOLERANCE;

    private double targetVelocityTPS = 0;
    
    private double lastError = 0.0;
    private double targetAngle = 0.0; // Radians ("Rad")
    private double virtualDist = 0.0; // Virtual Distance (Inches)

    public void init(HardwareMap hardwareMap) {
        turretMotor = new Motor(hardwareMap, "turretMotor");
        turretMotor.resetEncoder();
        turretMotor.setRunMode(Motor.RunMode.RawPower);
        turretMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        // turretMotor.setInverted(true);

        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");
        shooterMotor.setRunMode(Motor.RunMode.VelocityControl);
        shooterMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setVeloCoefficients(1.1, 0, 0);
        // shooterMotor.setFeedforwardCoefficients();
    }

    public void turnToTarget(double robotX, double robotY, double robotHeading,
                             double robotVx, double robotVy, double robotOmega,
                             double targetX, double targetY, double shotSpeed) {
        double distance = Math.hypot(targetX - robotX, targetY - robotY);
        double timeOfFlight = (shotSpeed > 0) ? (distance / shotSpeed) : 0.0;

        double virtualX = targetX - (robotVx * timeOfFlight);
        double virtualY = targetY - (robotVy * timeOfFlight);

        virtualDist = Math.hypot(virtualX - robotX, virtualY - robotY);

        double fieldAngle = Math.atan2(virtualY - robotY, virtualX - robotX);
        double desiredAngle = angleWrap(fieldAngle - robotHeading);

        turnToAngle(desiredAngle, robotOmega);
    }

    public void turnToAngle(double desiredAngleRadians, double angVel) {
        targetAngle = Range.clip(desiredAngleRadians, MIN_ANG, MAX_ANG);

        double currentAngle = getCurrentAngleRadians();
        double error = angleWrap(targetAngle - currentAngle);
        double derivative = error - lastError;
        lastError = error;

        double power = (error * kP) + (derivative * kD) - (angVel * kF_chassis);
        turretMotor.set(Range.clip(power, -1.0, 1.0));
    }

    public boolean isTurned(double toleranceDegrees) {
        double error = Math.abs(angleWrap(targetAngle - getCurrentAngleRadians()));
        return error <= Math.toRadians(toleranceDegrees);
    }

    public double getAim() { return turretMotor.getCurrentPosition() / TPRAD; }

    public double virtualDist() { return virtualDist; }

    public void stopTurret() { turretMotor.stopMotor(); }

    private double angleWrap(double angle) {
        while (angle > Math.PI) angle -= 2.0 * Math.PI;
        while (angle < -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }

    // Set target RPM
    public void shootAtRPM(double rpm) {
        double cpr = shooterMotor.getCPR();
        if (cpr <= 0) return;
        targetVelocityTPS = (Math.abs(rpm) * cpr / 60.0) * 11/10;
    }

    // Update the velocity controller continuously
    public void updateShooter() {
        if (targetVelocityTPS > 0) { shooterMotor.setVelocity(targetVelocityTPS); }
    }

    public double shooterRPM() {
        double cpr = shooterMotor.getCPR();
        if (cpr <= 0) return 0;
        // return Math.abs(shooterMotor.getVelocity()) / cpr * 60.0;
        return shooterMotor.getVelocity() / cpr * 60.0;
    }

    public boolean shooterAtTargetVel() {
        if (targetVelocityTPS <= 0) return false;
        return Math.abs(Math.abs(shooterMotor.getVelocity()) - targetVelocityTPS) <= velTol;
    }

    public double shooterTargetRPM() {
        double cpr = shooterMotor.getCPR();
        if (cpr <= 0) return 0;
        return targetVelocityTPS / cpr / 60.0;
    }

    public double shooterPower() { return shooterMotor.get(); }

    public double shooterCPR() { return shooterMotor.getCPR(); }

    public double shooterMaxTPS() { return shooterMotor.ACHIEVABLE_MAX_TICKS_PER_SECOND; }

    public void stopShooter() {
        targetVelocityTPS = 0;
        shooterMotor.stopMotor();
    }

    public double shooterTPS() { return Math.abs(shooterMotor.getVelocity()); }
}
