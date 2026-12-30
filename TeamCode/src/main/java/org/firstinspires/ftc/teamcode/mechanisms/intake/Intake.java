package org.firstinspires.ftc.teamcode.mechanisms.intake;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.LambdaCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Intake extends SubsystemBase {

    private final Motor intakeMotor;
    private final CRServo leftIntakeServo;
    private final CRServo rightIntakeServo;
    private final Telemetry telemetry;

    public Intake(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        intakeMotor = new Motor(hardwareMap, IntakeConstants.motorName);
        intakeMotor.setRunMode(Motor.RunMode.RawPower);

        leftIntakeServo = new CRServo(hardwareMap, IntakeConstants.leftServoName);
        rightIntakeServo = new CRServo(hardwareMap, IntakeConstants.rightServoName);
    }

    public Command startMotor() {
        return run(() -> intakeMotor.set(IntakeConstants.motorPower));
    }

    public Command stopMotor() {
        return run(() -> intakeMotor.stopMotor());
    }

    public Command startServos() {
        return run(() -> {
            leftIntakeServo.set(IntakeConstants.servoPower);
            rightIntakeServo.set(-IntakeConstants.servoPower);
        });
    }

    public Command stopServos() {
        return run(() -> {
            leftIntakeServo.set(0);
            rightIntakeServo.set(0);
        });
    }

    public Command intake() {
        return LambdaCommand.from(new ParallelCommandGroup(startMotor(), startServos()))
            .setEnd(() -> CommandScheduler.getInstance().schedule(
                new ParallelCommandGroup(stopMotor(), stopServos())
            ));
    }

    @Override
    public void periodic() {
        telemetry.addData("Intake Motor Power", intakeMotor.get());
        telemetry.addData("Intake Left Servo", leftIntakeServo.get());
        telemetry.addData("Intake Right Servo", rightIntakeServo.get());
    }
}
