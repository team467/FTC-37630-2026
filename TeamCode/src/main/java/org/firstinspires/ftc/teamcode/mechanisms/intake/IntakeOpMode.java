package org.firstinspires.ftc.teamcode.mechanisms.intake;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.RunCommand;

@TeleOp(name = "Intake OpMode")
public class IntakeOpMode extends CommandOpMode {
    private Intake intake;
    private GamepadEx driverOp;

    @Override
    public void initialize() {
        intake = new Intake(hardwareMap, telemetry);
        driverOp = new GamepadEx(gamepad1);

        Command intake = this.intake.intake();
        // Press A to toggle the intake motor on/off
        driverOp.getGamepadButton(GamepadKeys.Button.A)
            .whenActive(intake).whenInactive(intake::cancel);

        // Press B to toggle the flower intake mechanism
        driverOp.getGamepadButton(GamepadKeys.Button.B)
            .whenActive(this.intake.flowerIntake(true))
            .whenInactive(this.intake.flowerIntake(false));

        schedule(new RunCommand(telemetry::update));
    }
}