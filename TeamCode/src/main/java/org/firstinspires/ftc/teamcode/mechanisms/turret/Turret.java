package org.firstinspires.ftc.teamcode.mechanisms.turret;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.geometry.Pose2d;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.HivePosition;
import static org.firstinspires.ftc.teamcode.mechanisms.turret.TurretConstants.*;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class Turret extends SubsystemBase {

    private Supplier<Pose2d> getPose;
    private GoBildaPinpointDriver pinpoint;
    private MotorEx turretMotor;
    private PIDFController positionPIDF = new PIDFController(kP, 0.0, kD, 0.0);

    private Telemetry telemetry;

    private double targetAngleRad = 0.0;

    public Turret(HardwareMap hardwareMap, Supplier<Pose2d> getPose, Telemetry telemetry) {
        this.getPose = getPose;
        this.telemetry = telemetry;

        turretMotor = new MotorEx(hardwareMap, "turretMotor");
        turretMotor.resetEncoder();

        turretMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.BRAKE);
    }

    public Command aimToHive() {
        return moveToAngle(this::getAngleToHive);
    }
        
    public double getHeadingRadians() {
        return getPose.get().getHeading();
        // return pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
    }
    public Command moveToAngle(DoubleSupplier angle) {
        return run(() -> {
            double target = angle.getAsDouble() - getHeadingRadians();
            target = angleWrap(target);
            if (!Double.isFinite(target)) {
                turretMotor.set(0);
                return;
            }
            targetAngleRad = constrainAngle(angleWrap(target));
            double power = positionPIDF.calculate(targetAngleRad, getTurretAngle());
            turretMotor.set(power);
        });
    }

    public boolean isAtTarget(double toleranceRadians) {
        double error = Math.abs(angleWrap(targetAngleRad - getTurretAngle()));
        return error <= Math.toRadians(toleranceRadians);
    }

    private double getTurretAngle() {
        return turretMotor.getCurrentPosition() / TICKS_PER_RADIAN;
    }

    public double getAngleToHive() {
        Pose2d pose = getPose.get();
        double robotX = pose.getX();
        double robotY = pose.getY();
        double robotHeading = pose.getHeading();
        double hiveX = HivePosition.getHivePosition().x;
        double hiveY = HivePosition.getHivePosition().z;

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
                TURRET_OFFSET_X * cos - TURRET_OFFSET_Y * sin;
        double cameraY = robotY +
                TURRET_OFFSET_X * sin + TURRET_OFFSET_Y * cos;

        double dx = hiveX - cameraX;
        double dy = hiveY - cameraY;

        if (dx == 0.0 && dy == 0.0) {
            return 0;
        }

        return angleWrap(Math.atan2(dy, dx) - robotHeading);
    }

    private double angleWrap(double angle) {
        angle %= (2.0 * Math.PI);
        if (angle > Math.PI)
            angle -= 2.0 * Math.PI;
        else if (angle < -Math.PI)
            angle += 2.0 * Math.PI;
        return angle;
    }

    private double constrainAngle(double angle) {
        return Range.clip(angle, -TURRET_ANGLE_LIMIT, TURRET_ANGLE_LIMIT);
    }
}