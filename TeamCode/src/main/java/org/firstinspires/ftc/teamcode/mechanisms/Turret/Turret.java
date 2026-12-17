package org.firstinspires.ftc.teamcode.mechanisms.Turret;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

public class Turret {

    private MotorEx turretMotor;
    PIDFController pidf;
    private MotorEx shooterMotor;
    private double targetVelocityTPS = 0;
    private static final double VELOCITY_TOLERANCE = 75;
    private static final double GEAR_RATIO = 19.2;

    private static final double TICKS_PER_REV = 312;
    private static final double TURRET_GEAR_RATIO = 4.1;
    private static final double TICKS_PER_RADIAN = (TICKS_PER_REV * TURRET_GEAR_RATIO) / (2.0 * Math.PI);

    private static final double MIN_ANGLE_RAD = Math.toRadians(-135);
    private static final double MAX_ANGLE_RAD = Math.toRadians(135);

    private static double kP = 0.8;
    private static double kF = 0.8;
    private static double kD = 0.05;
    private static double kI = 0;
    private static double kF_Chassis = 0.15;

    private double lastError = 0.0;
    private double integralSum = 0.0;
    private double targetAngleRad = 0.0;
    private double virtualDistanceInches = 0.0;
    private static final double MAX_I_SUM = 1.0;

    public void positionPIDF() {
        PIDFController positionPIDF;
        positionPIDF = new PIDFController(kP, kI, kD, kF_Chassis);
        pidf.setP(0.37);
        pidf.setI(0.05);
        pidf.setD(1.02);
        kP = pidf.getP();
        kI = pidf.getI();
        kD = pidf.getD();
        kF_Chassis = pidf.getF();
        positionPIDF.setPIDF(kP, kI, kD, 0.7);
        positionPIDF.setSetPoint(1200);
        turretMotor.stopMotor();
    }


    public void init() {

        turretMotor = new MotorEx(hardwareMap, "turretMotor");
        turretMotor.resetEncoder();


        turretMotor.setRunMode(MotorEx.RunMode.PositionControl);
        turretMotor.setPositionCoefficient(0.05);  // tune this value
        turretMotor.setPositionTolerance(5);

        turretMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.BRAKE);
        // turretMotor.setInverted(true);
        {
            turretMotor.setTargetPosition(12);// change value when testing
            turretMotor.set(0.75);
        }
        }

    {

        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");

        shooterMotor.setRunMode(MotorEx.RunMode.VelocityControl);
        shooterMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.FLOAT);
        shooterMotor.setVeloCoefficients(1.1, 0, 0);
//        shooterMotor.setFeedforwardCoefficients();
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
        {
            if (Math.abs(lastError) < Math.toRadians(5)) {
                integralSum += lastError;
            } else {
                integralSum = 0;
            }
        }
    }
    public void moveToAngle(double desiredAngleRadians, double robotOmega) {
        pidf = new PIDFController(kP, kI, kD, kF_Chassis);
        targetAngleRad = Range.clip(desiredAngleRadians, MIN_ANGLE_RAD, MAX_ANGLE_RAD);
        double currentAngle = getCurrentAngleRadians();
        double pidfPower = pidf.calculate(currentAngle, targetAngleRad);
        double power = pidfPower - (robotOmega * kF);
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