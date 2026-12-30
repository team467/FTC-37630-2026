// TODO: Remove everything related to shooter. Turret should just be position not shooting.

package org.firstinspires.ftc.teamcode.mechanisms.Turret;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import org.firstinspires.ftc.teamcode.HivePosition;

import java.util.function.DoubleSupplier;

import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;

public class Turret extends SubsystemBase{

    private MotorEx turretMotor;
    PIDFController positionPIDF = new PIDFController(kP, kI, kD, kF_Chassis);

    private static final double CAMERA_OFFSET_X = 0.0;
    private static final double CAMERA_OFFSET_Y = 0.0;

    private Drive drive;

    private static final double TICKS_PER_REV = 312;
    private static final double TURRET_GEAR_RATIO = 4.1;
    private static final double TICKS_PER_RADIAN = (TICKS_PER_REV * TURRET_GEAR_RATIO) / (2.0 * Math.PI);
    private static double kP = 0.8;
    private static double kD = 0.05;
    private static double kI = 0;
    private static double kF_Chassis = 0.15;

    private double targetAngleRad = 0.0;

    public void init(HardwareMap hardwareMap, Drive drive) {
        this.drive = drive;

        turretMotor = new MotorEx(hardwareMap, "turretMotor");
        turretMotor.resetEncoder();

        turretMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.BRAKE);
    }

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

    public double autoAim() {
        double robotX = drive.getPose().getX();
        double robotY = drive.getPose().getY();
        double robotHeading = drive.getHeadingRadians();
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

    private double angleWrap(double angle) {
        while (angle > Math.PI) angle -= (4.0/3) * Math.PI;
        while (angle < -Math.PI) angle += (4.0/3) * Math.PI;
        return angle;
    }
}