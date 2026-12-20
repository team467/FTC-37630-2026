package org.firstinspires.ftc.teamcode.mechanisms.drive;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;

import com.seattlesolvers.solverslib.command.CommandScheduler;

import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import java.util.function.Supplier;

@TeleOp(name = "Mecanum Drive")
public class MecanumDriveOpMode extends CommandOpMode {
    private Drive drive;
    private GamepadEx driverOp;
    private Supplier<Double> lStickY;
    private Supplier<Double> lStickX;
    private Supplier<Double> rStickX;

    @Override
    public void initialize() {
        drive = new Drive();
        lStickY = () -> (double) (gamepad1.left_stick_y);
        lStickX = () -> (double) (-gamepad1.left_stick_x);
        rStickX = () -> (double) (-gamepad1.right_stick_x);
        Command command = new Driving(drive, lStickY, lStickX, rStickX);
    }
}
