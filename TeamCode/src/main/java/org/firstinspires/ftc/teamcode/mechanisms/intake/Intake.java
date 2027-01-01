package org.firstinspires.ftc.teamcode.mechanisms.intake;

import static org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeConstants.motorPower;
import static org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeConstants.ON_POS;
import static org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeConstants.OFF_POS;
import static org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeConstants.SERVO_RANGE;

import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Intake extends SubsystemBase {
    private Motor intakeMotor;
    private ServoEx flowerServo;
    private Telemetry telemetry;

    private void init(HardwareMap hardwareMap) {
        intakeMotor = new Motor(hardwareMap, IntakeConstants.motorName);
        intakeMotor.setRunMode(Motor.RunMode.RawPower);
        flowerServo = new ServoEx(hardwareMap, IntakeConstants.flowerIntakeServoName, SERVO_RANGE);
    }

    public Intake(HardwareMap hardwareMap) { init(hardwareMap); }
    public Intake(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        init(hardwareMap);
    }

    public Command intake(boolean reverse) { return runEnd(
        () -> intakeMotor.set(reverse ? -motorPower : motorPower),
        () -> intakeMotor.stopMotor()
    ); }

    public Command stopMotor() {
        return run(() -> intakeMotor.stopMotor());
    }

    public Command flowerIntake(boolean on) {
        return new InstantCommand(() -> flowerServo.set(on ? ON_POS : OFF_POS));
    }

    @Override
    public void periodic() { if (telemetry != null) {
        telemetry.addData("Intake Motor Power", intakeMotor.get());
        telemetry.addData("Flower Intake Servo Position", flowerServo.get());
    } }
}