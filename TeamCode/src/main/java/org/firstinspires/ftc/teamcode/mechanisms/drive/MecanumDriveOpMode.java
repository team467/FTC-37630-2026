package org.firstinspires.ftc.teamcode.mechanisms.drive;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;

@TeleOp(name = "Mecanum Drive")
public class MecanumDriveOpMode extends CommandOpMode {
    private Drive drive;

    @Override
    public void initialize() {
        drive = new Drive();
        drive.init(hardwareMap, telemetry);

        drive.setDefaultCommand(drive.driveFieldRelative(
                () -> gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> -gamepad1.right_stick_x
        ));
    }
}
