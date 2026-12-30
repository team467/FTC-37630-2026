package org.firstinspires.ftc.teamcode.mechanisms.intake;

import static org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeConstants.motorPower;
import static org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeConstants.servoPower;
import static org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeConstants.ON_POS;
import static org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeConstants.OFF_POS;

import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.LambdaCommand;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Intake extends SubsystemBase {
    private Motor intakeMotor;
    private CRServo servo;
    private Telemetry telemetry;

    private void init(HardwareMap hardwareMap) {
        intakeMotor = new Motor(hardwareMap, IntakeConstants.motorName);
        intakeMotor.setRunMode(Motor.RunMode.RawPower);
        servo = new CRServo(hardwareMap, IntakeConstants.flowerIntakeServoName);
        servo.setRunMode(Motor.RunMode.PositionControl);
    }

    public Intake(HardwareMap hardwareMap) { init(hardwareMap); }
    public Intake(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        init(hardwareMap);
    }

    public Command intake() { return LambdaCommand.from(run(() ->
        intakeMotor.set(motorPower)
    )).setIsFinished(() -> false).setEnd(() -> CommandScheduler.getInstance().schedule(
        stopMotor()
    ));}

    public Command stopMotor() {
        return run(() -> intakeMotor.stopMotor());
    }

    public Command flowerIntake(boolean on) {
        return LambdaCommand.from(runOnce(() -> {
            if (on) {servo.setTargetPosition(ON_POS);}
            else { servo.setTargetPosition(OFF_POS); }
        })).setExecute(() ->
                servo.set(servoPower)
        ).setIsFinished(() ->
                servo.atTargetPosition()
        ).setEnd(() ->
                servo.stopMotor()
        );
    }

    public Command stopServo() { return runOnce(() -> servo.stopMotor()); }

    @Override
    public void periodic() { if (telemetry != null) {
        telemetry.addData("Intake Motor Power", intakeMotor.get());
        telemetry.addData("Flower Intake Servo Power", servo.get());
        telemetry.addData("Flower Intake Servo Position", servo.getCurrentPosition());
    } }
}