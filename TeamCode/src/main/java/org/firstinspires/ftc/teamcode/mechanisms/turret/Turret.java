package org.firstinspires.ftc.teamcode.mechanisms.turret;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.geometry.Pose2d;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.HivePosition;
import static org.firstinspires.ftc.teamcode.mechanisms.turret.TurretConstants.*;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;

public class Turret extends SubsystemBase {

    private Supplier<Pose2d> getPose;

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
    public Command moveToAngle(DoubleSupplier angle) {
        return run(() -> {
            targetAngleRad = angleWrap(angle.getAsDouble());
            double power = positionPIDF.calculate(targetAngleRad, getPose.get().getHeading());
            turretMotor.set(power);
        });
    }

    public boolean isAtTarget(double toleranceRadians) {
        double error = Math.abs(angleWrap(targetAngleRad - getPose.get().getHeading()));
        return error <= Math.toRadians(toleranceRadians);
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
        while (angle > Math.PI)
            angle -= (4.0 / 3) * Math.PI;
        while (angle < -Math.PI)
            angle += (4.0 / 3) * Math.PI;
        return angle;
    }
}