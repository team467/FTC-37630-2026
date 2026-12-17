package org.firstinspires.ftc.teamcode.mechanisms.indexer;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

@TeleOp(name = "IndexerOpMode", group = "TeleOp")
public class IndexerOpMode extends CommandOpMode {

    private Indexer indexer;
    private GamepadEx driverOp;

    @Override
    public void initialize() {
        indexer = new Indexer(hardwareMap, telemetry);
        driverOp = new GamepadEx(gamepad1);

        // Press X to start the indexer, release to stop it
        driverOp.getGamepadButton(GamepadKeys.Button.X)
                .whenPressed(indexer.start())
                .whenReleased(indexer.stop());
    }

    @Override
    public void loop() {
        // Press X for forward treadmill, B for reverse treadmill
        indexer.indexerLoop(gamepad1.x, gamepad1.b);
        telemetry.update();
    }
}
