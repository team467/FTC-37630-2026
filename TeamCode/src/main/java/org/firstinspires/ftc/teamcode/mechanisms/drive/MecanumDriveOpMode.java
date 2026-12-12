
package org.firstinspires.ftc.teamcode.mechanisms.drive;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.CommandOpMode;

import org.firstinspires.ftc.teamcode.mechanisms.drive.commands.DriveFieldRelativeCommand;

@TeleOp(name = "Mecanum Drive")
public class MecanumDriveOpMode extends CommandOpMode {

    private final Drive drive = new Drive();

    @Override
    public void initialize() {
        drive.init(hardwareMap);
    }

    @Override
    public void preRun() {
        schedule(new DriveFieldRelativeCommand(
                drive,
                () -> (double) gamepad1.left_stick_y,
                () -> (double) -gamepad1.left_stick_x,
                () -> (double) -gamepad1.right_stick_x
        ));
    }

    @Override
    public void run() {
        super.run();

        telemetry.addData("Device ID", drive.getDeviceID());
        telemetry.addData("Heading", drive.getHeadingDegrees());
        telemetry.addData("Pose", drive.getPose());
        telemetry.addData("Pinpoint Status", drive.getStatus());
        telemetry.update();
    }

    @Override
    public void end() {
        drive.stop();
        CommandScheduler.getInstance().cancelAll();
    }
}
