package org.firstinspires.ftc.teamcode.mechanisms.drive;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Mecanum Drive")
public class MecanumDriveOpMode extends OpMode {

    private final Drive drive = new Drive();

    @Override
    public void init() {
        drive.init(hardwareMap);
        
        drive.setDrivePID(
                DriveConstants.DRIVE_KP,
                DriveConstants.DRIVE_KI,
                DriveConstants.DRIVE_KD
        );
    }

    @Override
    public void loop() {

        telemetry.addData("Device ID", drive.getDeviceID());

        drive.driveFieldRelative(
                gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );

        telemetry.addData("Heading", drive.getHeadingDegrees());
        telemetry.addData("Pose", drive.getPose());
        telemetry.addData("Pinpoint Status", drive.getStatus());
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
    }
}
