package org.firstinspires.ftc.teamcode.mechanisms.intake;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Intake extends SubsystemBase {

    private final Motor intakeMotor;
    private final CRServo leftIntakeServo;
    private final CRServo rightIntakeServo;
    private final Telemetry telemetry;

    // Used by Orchestrator / RegressionOpMode
    public Intake(HardwareMap hardwareMap) {
        this(hardwareMap, null);
    }

    public Intake(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        intakeMotor = new Motor(hardwareMap, IntakeConstants.motorName);
        intakeMotor.setRunMode(Motor.RunMode.RawPower);

        leftIntakeServo = new CRServo(hardwareMap, IntakeConstants.leftServoName);
        rightIntakeServo = new CRServo(hardwareMap, IntakeConstants.rightServoName);
    }

    public Command start() {
        return runOnce(() -> {
            runMotor();
            runServos();
        });
    }

    public Command stop() {
        return runOnce(() -> {
            stopMotor();
            stopServos();
        });
    }

    public void runMotor() {
        intakeMotor.set(IntakeConstants.motorPower);
    }

    public void stopMotor() {
        intakeMotor.stopMotor();
    }

    public void runServos() {
        leftIntakeServo.set(IntakeConstants.servoPower);
        rightIntakeServo.set(-IntakeConstants.servoPower);
    }

    public void stopServos() {
        leftIntakeServo.set(0);
        rightIntakeServo.set(0);
    }

    public void reverseServos() {
        leftIntakeServo.set(IntakeConstants.servoReversePower);
        rightIntakeServo.set(IntakeConstants.servoReversePower);
    }

    @Override
    public void periodic() {
        if (telemetry == null) return;

        telemetry.addData("Intake Motor Power", intakeMotor.get());
        telemetry.addData("Intake Left Servo", leftIntakeServo.get());
        telemetry.addData("Intake Right Servo", rightIntakeServo.get());
    }
}
