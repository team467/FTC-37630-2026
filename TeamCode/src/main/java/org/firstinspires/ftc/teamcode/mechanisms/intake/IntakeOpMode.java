package org.firstinspires.ftc.teamcode.mechanisms.intake;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

@TeleOp(name = "Intake OpMode")
public class IntakeOpMode extends CommandOpMode {

    private Intake intake;
    private GamepadEx driverOp;

    @Override
    public void initialize() {
        intake = new Intake(hardwareMap, telemetry);
        driverOp = new GamepadEx(gamepad1);

        // Press A to toggle the intake motor on/off
        driverOp.getGamepadButton(GamepadKeys.Button.A)
                .toggleWhenPressed(intake.startMotor(), intake.stopMotor());

        // Press B to toggle the intake servos on/off
        driverOp.getGamepadButton(GamepadKeys.Button.B)
                .toggleWhenPressed(intake.startServos(), intake.stopServos());
    }

    @Override
    public void run() {
        super.run();
        telemetry.update();
    }
}
