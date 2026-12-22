package org.firstinspires.ftc.teamcode.mechanisms;

import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.TARGET_RPM;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import org.firstinspires.ftc.teamcode.mechanisms.drive.commands.DriveFieldRelativeCommand;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.vision.Vision;

@TeleOp(name = "Orchestrator")
public class Orchestrator extends CommandOpMode {

    private Drive drive;
    private Vision vision;

    @Override
    public void initialize() {
        drive = new Drive();
        drive.init(hardwareMap);

        Intake intake = new Intake(hardwareMap, telemetry);
        Shooter shooter = new Shooter(hardwareMap, telemetry);
        Indexer indexer = new Indexer(hardwareMap, telemetry);
        vision = new Vision(hardwareMap);

        GamepadEx driver = new GamepadEx(gamepad1);

        // Sticks: drive (runs whenever nothing else is using the drive)
        drive.setDefaultCommand(new DriveFieldRelativeCommand(
                drive,
                () -> (double) gamepad1.left_stick_y,
                () -> (double) -gamepad1.left_stick_x,
                () -> (double) gamepad1.right_stick_x
        ));

        // TODO: use vision.getBestDetection() to correct the drive pose

        // A: intake motor on/off
        driver.getGamepadButton(GamepadKeys.Button.A)
                .toggleWhenPressed(intake.startMotor(), intake.stopMotor());

        // B: intake servos on/off
        driver.getGamepadButton(GamepadKeys.Button.B)
                .toggleWhenPressed(intake.startServos(), intake.stopServos());

        // Right bumper: shooter on/off
        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .toggleWhenPressed(shooter.shootAtRPM(TARGET_RPM), shooter.stop());

        // Indexer: runs while left bumper is held, or when the shooter is up to speed
        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .or(new Trigger(shooter::isAtTargetVelocity))
                .whenActive(indexer.start())
                .whenInactive(indexer.stop());
    }

    @Override
    public void run() {
        super.run();
        telemetry.addData("Heading", drive.getHeadingDegrees());
        telemetry.update();
    }

    @Override
    public void end() {
        vision.close();
    }
}
