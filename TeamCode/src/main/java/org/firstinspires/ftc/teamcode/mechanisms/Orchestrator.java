
package org.firstinspires.ftc.teamcode.mechanisms;

import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.TARGET_RPM;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import org.firstinspires.ftc.teamcode.mechanisms.drive.DriveCommand;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.vision.Vision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp(name = "Orchestrator")
public class Orchestrator extends CommandOpMode {

    private Drive drive;
    private Indexer indexer;
    private Shooter shooter;
    private Intake intake;
    private Vision vision;

    private GamepadEx driverOp;

    @Override
    public void initialize() {
        drive = new Drive();
        drive.init(hardwareMap);

        indexer = new Indexer(hardwareMap, telemetry);
        shooter = new Shooter(hardwareMap, telemetry);
        intake = new Intake(hardwareMap, telemetry);
        vision = new Vision(hardwareMap);

        driverOp = new GamepadEx(gamepad1);

        // Sticks: field-centric drive
        drive.setDefaultCommand(new DriveCommand(
                drive,
                () -> driverOp.getLeftY(),
                () -> -driverOp.getLeftX(),
                () -> driverOp.getRightX()
        ));

        // Correct odometry with AprilTags
        schedule(new RunCommand(() -> {
            AprilTagDetection target = vision.getBestDetection();
            if (target != null) {
                drive.setPose(target.robotPose);
            }
        }));

        // A: toggle intake
        driverOp.getGamepadButton(GamepadKeys.Button.A)
                .toggleWhenPressed(intake.start(), intake.stop());

        // Right bumper: toggle shooter
        driverOp.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .toggleWhenPressed(shooter.shootAtRPM(TARGET_RPM), shooter.stop());

        // Indexer: runs while left bumper is held or once the shooter is up to speed
        new Trigger(() -> driverOp.getButton(GamepadKeys.Button.LEFT_BUMPER)
                || shooter.isAtTargetVelocity())
                .whenActive(indexer.start())
                .whenInactive(indexer.stop());
    }

    @Override
    public void run() {
        super.run();
        telemetry.update();
    }

    @Override
    public void end() {
        vision.close();
    }
}
