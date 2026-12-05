package org.firstinspires.ftc.teamcode.mechanisms.drive;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

import org.firstinspires.ftc.teamcode.mechanisms.vision.Vision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp(name = "Drive + Vision")
public class MecanumDriveOpMode extends CommandOpMode {

    private Drive drive;
    private Vision vision;
    private GamepadEx driverOp;

    @Override
    public void initialize() {
        drive = new Drive();
        drive.init(hardwareMap);
        vision = new Vision(hardwareMap);
        driverOp = new GamepadEx(gamepad1);

        // Sticks drive the robot whenever no other command is using the drive
        drive.setDefaultCommand(new DriveCommand(
                drive,
                () -> driverOp.getLeftY(),
                () -> -driverOp.getLeftX(),
                () -> driverOp.getRightX()
        ));

        telemetry.addLine("Drive initialized");
        telemetry.update();
    }

    @Override
    public void run() {
        super.run();

        // Correct odometry with AprilTags
        AprilTagDetection target = vision.getBestDetection();
        if (target != null) {
            drive.setPose(target.robotPose);
        }

        telemetry.addData("Odometry pose", drive.getPose());
        telemetry.update();
    }

    @Override
    public void end() {
        vision.close();
    }
}
