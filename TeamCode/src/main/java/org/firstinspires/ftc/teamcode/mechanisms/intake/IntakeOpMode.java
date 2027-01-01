package org.firstinspires.ftc.teamcode.mechanisms.intake;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.RunCommand;

@TeleOp(name = "Intake OpMode")
public class IntakeOpMode extends CommandOpMode {
    @Override
    public void initialize() {
        Intake intake = new Intake(hardwareMap, telemetry);
        GamepadEx driverOp = new GamepadEx(gamepad1);

        Command intakeCommand = intake.intake(false);
        // Hold A to intake
        driverOp.getGamepadButton(GamepadKeys.Button.A)
            .whenActive(intakeCommand).whenInactive(intakeCommand::cancel);

        Command outtake = intake.intake(true);
        // Hold Y to outtake
        driverOp.getGamepadButton(GamepadKeys.Button.Y)
            .whenActive(outtake).whenInactive(outtake::cancel);

        // Hold B for the flower intake
        driverOp.getGamepadButton(GamepadKeys.Button.B)
            .whenActive(intake.flowerIntake(true))
            .whenInactive(intake.flowerIntake(false));

        schedule(new RunCommand(telemetry::update));
    }
}