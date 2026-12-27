package org.firstinspires.ftc.teamcode.mechanisms.Turret;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.geometry.Pose2d;
import com.seattlesolvers.solverslib.geometry.Rotation2d;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

public class Turret extends SubsystemBase {

public class Turret {
    private static final GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
private GoBildaPinpointDriver pinpoint;
    private MotorEx turretMotor;
    PIDFController positionPIDF = new PIDFController(kP, kI, kD, kF_Chassis);
    private double targetVelocityTPS = 0;
    private static final double VELOCITY_TOLERANCE = 75;

    private static final double TICKS_PER_REV = 360;
    private static final double TURRET_GEAR_RATIO = 4.1;
    private static final double TICKS_PER_RADIAN = (TICKS_PER_REV * TURRET_GEAR_RATIO) / (2.0 * Math.PI);
    public static double kP = 0.8;
    public static double kF = 0.8;
    public static double kD = 0.05;
    public static double kI = 0;
    public static double kF_Chassis = 0.15;

    private double lastError = 0.0;
    private double targetAngleRad = 0.0;
    private double virtualDistanceInches = 0.0;



    public void init() {
        turretMotor = new MotorEx(hardwareMap, "turretMotor");
        turretMotor.resetEncoder();
        //turretMotor.setRunMode(MotorEx.RunMode.PositionControl);
        //turretMotor.setPositionCoefficient(0.05);
        //turretMotor.setPositionTolerance(5);
        turretMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.BRAKE);

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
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
        double power = positionPIDF.calculate(currentAngle, angle);
        turretMotor.set(Range.clip(power, -1.0, 1.0));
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
    public void setPose(double x, double y, double headingRadians) {
        pinpoint.setPosition(
                new Pose2D(
                        DistanceUnit.INCH,
                        x,
                        y,
                        AngleUnit.RADIANS,
                        headingRadians
                )
        );
    }
    public double getHeadingDegrees() {
        return pinpoint.getHeading(AngleUnit.DEGREES);
    }

    public double getHeadingRadians() {
        return pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
    }

    public Pose2d getPose() {
        return new Pose2d(
                pinpoint.getPosition().getX(DistanceUnit.INCH),
                pinpoint.getPosition().getY(DistanceUnit.INCH),
                new Rotation2d(getHeadingRadians())
        );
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
