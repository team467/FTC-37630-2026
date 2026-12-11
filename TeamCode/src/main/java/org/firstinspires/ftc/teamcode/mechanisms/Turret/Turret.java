package org.firstinspires.ftc.teamcode.mechanisms.Turret;
import static com.sun.tools.javac.jvm.ByteCodes.error;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
public class Turret {
    private Motor turretMotor;
    private MotorEx shooterMotor;

    private static final double TICKS_PER_REV = 312;
    private static final double TURRET_GEAR_RATIO = 4.1;
    private static final double TICKS_PER_RADIAN = (TICKS_PER_REV * TURRET_GEAR_RATIO) / (2.0 * Math.PI);

    private static final double MIN_ANGLE_RAD = Math.toRadians(-135);
    private static final double MAX_ANGLE_RAD = Math.toRadians(135);

    private static final double kP = 0.8;
    private static final double kD = 0.05;
    private static final double kI = 0;
    private static final double kF_chassis = 0.15;

    private double lastError = 0.0;
    private double integralSum = 0.0;
    private double targetAngleRad = 0.0;
    private double virtualDistanceInches = 0.0;
    private static final double MAX_I_SUM = 1.0;
    PIDFController pidf = new PIDFController(kP, kI, kD, kF_chassis);
    pidf.setSetPoint(1200);
    double output = pidf.calculate(
            turretMotor.getCurrentPosition(), setpoint
    );
    while (!PIDFController.atSetPoint()) {
        double output = PIDFController.calculate(
                turretMotor.getCurrentPosition()  // the measured value
        );
        turretMotor.setVelocity(output);
    }
turretMotor.stopMotor();

    public void init() {

        turretMotor = new Motor(hardwareMap, "turretMotor");
        turretMotor.resetEncoder();
        turretMotor.setRunMode(Motor.RunMode.RawPower);
        turretMotor.setRunMode(Motor.RunMode.PositionControl);
        turretMotor.setPositionCoefficient(0.05);  // tune this value
        turretMotor.setPositionTolerance(5);    // allowed error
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

    {
        if (Math.abs(error) < Math.toRadians(5)) {
            integralSum += error;
        } else {
            integralSum = 0;
        }
    }
    public void moveToAngle(double desiredAngleRadians, double robotOmega) {
        targetAngleRad = Range.clip(desiredAngleRadians, MIN_ANGLE_RAD, MAX_ANGLE_RAD);

        double currentAngle = getCurrentAngleRadians();
        double error = angleWrap(targetAngleRad - currentAngle);
        double derivative = error - lastError;
        lastError = error;
integralSum = Range.clip(integralSum + error, -MAX_I_SUM, MAX_I_SUM);
        lastError = error;
        double power = (error * kP)+(integralSum * kI) + (derivative * kD) - (robotOmega * kF_chassis);
        turretMotor.set(Range.clip(power, -1.0, 1.0));
        // SolversLib uses .set();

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
    private double targetVelocityTPS = 0;
    private static final double VELOCITY_TOLERANCE = 75;
    private static final double GEAR_RATIO = 19.2;

    public void init(HardwareMap hardwareMap) {
        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");

        shooterMotor.setRunMode(Motor.RunMode.VelocityControl);
        shooterMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setVeloCoefficients(1.1, 0, 0);
//        shooterMotor.setFeedforwardCoefficients();
    }
    public void shootAtRPM(double rpm) {
        setVelocityRPM(rpm);
    }
    public void setVelocityRPM(double rpm) {
        double cpr = shooterMotor.getCPR();

        if (cpr <= 0) return;

        targetVelocityTPS = (Math.abs(rpm) * cpr / 60.0) * 11/10;
    }
    public void update() {
        if (targetVelocityTPS > 0) {
            shooterMotor.setVelocity(targetVelocityTPS);
        }
    }

    public double getRPM() {
        double cpr = shooterMotor.getCPR();

        if (cpr <= 0) return 0;

        // return Math.abs(shooterMotor.getVelocity()) / cpr * 60.0;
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

        if (cpr <= 0) return 0;

        return targetVelocityTPS / cpr / 60.0;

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