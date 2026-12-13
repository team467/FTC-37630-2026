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

        // Press A to toggle intake on/off
        driverOp.getGamepadButton(GamepadKeys.Button.A)
                .toggleWhenPressed(intake.start(), intake.stop());
    }

    @Override
    public void run() {
        super.run();
        telemetry.update();
    }
}
