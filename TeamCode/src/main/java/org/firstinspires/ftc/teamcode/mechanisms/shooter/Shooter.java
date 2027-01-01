package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.RPM_PER_INCH;
import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.RPM_TOLERANCE;
import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.TARGET_DISTANCE;
import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.TARGET_RPM;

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

    private double targetRPM = 0;

    public Shooter(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");
        shooterMotor.setRunMode(Motor.RunMode.VelocityControl);
        shooterMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setVeloCoefficients(1.1, 0, 0);
    }

    public Command shootAtRPM(double rpm) {
        return run(() -> setRPM(rpm));
    }

    public Command shootToHive(DoubleSupplier distance) {
        return runEnd(
                () -> setRPM(TARGET_RPM + RPM_PER_INCH * (distance.getAsDouble() - TARGET_DISTANCE)),
                this::stopMotor
        );
    }

    public Command stop() {
        return run(this::stopMotor);
    }

    private void setRPM(double rpm) {
        targetRPM = rpm;
        shooterMotor.setVelocity(rpm * shooterMotor.getCPR() / 60.0 * 1.1);
    }

    private void stopMotor() {
        targetRPM = 0;
        shooterMotor.stopMotor();
    }

    public double getRPM() {
        return shooterMotor.getVelocity() / shooterMotor.getCPR() * 60.0;
    }

    public boolean isAtTargetVelocity() {
        return targetRPM > 0
                && Math.abs(Math.abs(getRPM()) - targetRPM) <= RPM_TOLERANCE;
    }

    @Override
    public void periodic() {
        telemetry.addData("Shooter RPM", getRPM());
        telemetry.addData("Shooter Target RPM", targetRPM);
        telemetry.addData("Shooter At Speed", isAtTargetVelocity());
    }
}
