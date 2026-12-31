package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import static org.firstinspires.ftc.teamcode.HivePosition.getHivePosition;

public class Shooter extends SubsystemBase {

    private final MotorEx shooterMotor;
    private final Telemetry telemetry;
    private final Drive drive;
    private final double turretHeight = 10.90339;

    // Target speed in ticks per second (0 means stopped)
    private double targetVelocityTPS = 0;

    private static final double VELOCITY_TOLERANCE = 20;

    public Shooter(HardwareMap hardwareMap, Telemetry telemetry, Drive drive) {
        this.telemetry = telemetry;
        this.drive = drive;

        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");
        shooterMotor.setRunMode(Motor.RunMode.VelocityControl);
        shooterMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
    }

    public Command shootAtRPM(double rpm) {
        return run(() -> {
            targetVelocityTPS = rpm * shooterMotor.getCPR() / 60.0;
            shooterMotor.setVelocity(targetVelocityTPS);
        });
    }

    public Command stop() {
        return run(() -> {
            targetVelocityTPS = 0;
            shooterMotor.stopMotor();
        });
    }

    public double getRPM() {
        return shooterMotor.getVelocity() / shooterMotor.getCPR() * 60.0;
    }

    public boolean isAtTargetVelocity() {
        if (targetVelocityTPS == 0) {
            return false;
        }

        double error = Math.abs(shooterMotor.getVelocity()) - targetVelocityTPS;
        return Math.abs(error) <= VELOCITY_TOLERANCE;
    }

    double distanceToRPM(double distance) {
        return distance; // TODO: Regression
    }

    public Command shootAtHive() {
        return run(() -> {
            double distance = Math.sqrt(
                    Math.pow(drive.getPose().getX() - getHivePosition().x, 2) +
                            Math.pow(drive.getPose().getY() - getHivePosition().z, 2) +
                            Math.pow(turretHeight - getHivePosition().y, 2));
            double rpm = distanceToRPM(distance);
            targetVelocityTPS = rpm * shooterMotor.getCPR() / 60.0;
            shooterMotor.setVelocity(targetVelocityTPS);
        });
    }

    @Override
    public void periodic() {
        double ticksPerRev = shooterMotor.getCPR();

        telemetry.addData("Shooter RPM", getRPM());
        telemetry.addData("Shooter Target RPM", targetVelocityTPS / ticksPerRev * 60.0);
        telemetry.addData("Shooter At Speed", isAtTargetVelocity());
    }
}
