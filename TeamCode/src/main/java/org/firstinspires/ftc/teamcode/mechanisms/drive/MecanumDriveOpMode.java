
package org.firstinspires.ftc.teamcode.mechanisms.drive;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.vision.Vision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp(name = "Drive + Vision")
public class MecanumDriveOpMode extends OpMode {

    private final Drive drive = new Drive();
    private Vision vision;

    @Override
    public void init() {
        drive.init(hardwareMap);
        vision = new Vision(hardwareMap);

        telemetry.addLine("Vision initialized");
        telemetry.addLine("Hold A to align and approach a tag");
        telemetry.update();
    }

    @Override
    public void loop() {
        drive.updateOdometry();

        AprilTagDetection target = vision.getBestDetection();

        if (target != null)
            drive.setPose(target.robotPose);

        drive.driveFieldRelative(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );

        telemetry.addData("Odometry pose", drive.getPose());
        telemetry.addData("Heading: ", drive.getHeadingDegrees());
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.driveFieldRelative(0, 0, 0);

        if (vision != null) {
            vision.close();
        }
    }
}