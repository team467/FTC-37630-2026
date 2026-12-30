package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.function.DoubleSupplier;

public class Shooter extends SubsystemBase {

    private final MotorEx shooterMotor;
    private final Telemetry telemetry;

    // Target speed in ticks per second (0 means stopped)
    private double targetVelocity = 0;

    private static final double VELOCITY_TOLERANCE = 75;

    public Shooter(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");
        shooterMotor.setRunMode(Motor.RunMode.VelocityControl);
        shooterMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setVeloCoefficients(1.1, 0, 0);
    }

    public Command shootToHive(DoubleSupplier distance) {
        return runEnd(
                () -> setRPM(getRPMForDistance(distance.getAsDouble())),
                () -> {
                    targetVelocity = 0;
                    shooterMotor.stopMotor();
                }
        );
    }

    // TODO: tune with real shots
    private double getRPMForDistance(double distance) {
        return distance;
    }

    private void setRPM(double rpm) {
        targetVelocity = rpm * shooterMotor.getCPR() / 60.0 * 1.1;
        shooterMotor.setVelocity(targetVelocity);
    }

    public double getRPM() {
        return shooterMotor.getVelocity() / shooterMotor.getCPR() * 60.0;
    }

    public boolean isAtTargetVelocity() {
        if (targetVelocity == 0) {
            return false;
        }
        double error = Math.abs(shooterMotor.getVelocity()) - targetVelocity;
        return Math.abs(error) <= VELOCITY_TOLERANCE;
    }

    @Override
    public void periodic() {
        double ticksPerRev = shooterMotor.getCPR();

        telemetry.addData("Shooter RPM", getRPM());
        telemetry.addData("Shooter Target RPM", targetVelocity / ticksPerRev * 60.0);
        telemetry.addData("Shooter At Speed", isAtTargetVelocity());
    }
}
