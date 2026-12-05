package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Shooter extends SubsystemBase {

    private final MotorEx shooterMotor;
    private final Telemetry telemetry;
    private double targetVelocityTPS = 0;

    private static final double VELOCITY_TOLERANCE = 75;

    public Shooter(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");
        shooterMotor.setRunMode(Motor.RunMode.VelocityControl);
        shooterMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setVeloCoefficients(1.1, 0, 0);
    }

    public Command shootAtRPM(double rpm) {
        return runOnce(() -> setVelocityRPM(rpm));
    }

    public void setVelocityRPM(double rpm) {
        double cpr = shooterMotor.getCPR();
        if (cpr <= 0) return;

        targetVelocityTPS = (Math.abs(rpm) * cpr / 60.0) * 11 / 10;
    }

    // Must run every loop in velocity mode
    public void update() {
        if (targetVelocityTPS > 0) {
            shooterMotor.setVelocity(targetVelocityTPS);
        }
    }

    public Command stop() {
        return runOnce(() -> {
            targetVelocityTPS = 0;
            shooterMotor.stopMotor();
        });
    }

    public boolean isAtTargetVelocity() {
        if (targetVelocityTPS <= 0) return false;

        return Math.abs(
                Math.abs(shooterMotor.getVelocity()) - targetVelocityTPS
        ) <= VELOCITY_TOLERANCE;
    }

    public double getRPM() {
        double cpr = shooterMotor.getCPR();
        if (cpr <= 0) return 0;

        return shooterMotor.getVelocity() / cpr * 60.0;
    }

    public double getTargetRPM() {
        double cpr = shooterMotor.getCPR();
        if (cpr <= 0) return 0;

        return targetVelocityTPS / cpr * 60.0;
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

    public double getVelocityTicksPerSecond() {
        return Math.abs(shooterMotor.getVelocity());
    }

    @Override
    public void periodic() {
        update();

        telemetry.addData("Shooter RPM", getRPM());
        telemetry.addData("Shooter Target RPM", getTargetRPM());
        telemetry.addData("Shooter At Speed", isAtTargetVelocity());
    }
}
