package org.firstinspires.ftc.teamcode.mechanisms;

import static org.firstinspires.ftc.teamcode.mechanisms.Turret.TurretConstants.AUDIENCE_CELL_X;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.TurretConstants.BLUE_HIVE_Y;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.TurretConstants.RED_HIVE_Y;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.TurretConstants.SCORING_CELL_X;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.button.Button;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.geometry.Pose2d;

import org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret;
import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.vision.Vision;

@TeleOp(name = "Orchestrator")
public class Orchestrator extends CommandOpMode {

    private static final double AIM_TOLERANCE_DEGREES = 3;

    private Drive drive;
    private Turret turret;
    private Shooter shooter;
    private Vision vision;

    private boolean isRed = true;

    @Override
    public void initialize() {
        drive = new Drive();
        drive.init(hardwareMap, telemetry);

        turret = new Turret();
        turret.init(hardwareMap);

        shooter = new Shooter(hardwareMap, telemetry);
        Intake intake = new Intake(hardwareMap, telemetry);
        Indexer indexer = new Indexer(hardwareMap, telemetry);
        vision = new Vision(hardwareMap, drive::setPose);

        GamepadEx driver = new GamepadEx(gamepad1);

        drive.setDefaultCommand(drive.driveFieldRelative(
                () -> gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> gamepad1.right_stick_x
        ));

        turret.setDefaultCommand(turret.moveToAngle(this::getHiveAngle));

        driver.getGamepadButton(GamepadKeys.Button.A)
                .toggleWhenPressed(intake.startMotor(), intake.stopMotor());

        driver.getGamepadButton(GamepadKeys.Button.B)
                .toggleWhenPressed(intake.startServos(), intake.stopServos());

        // Switch alliance
        driver.getGamepadButton(GamepadKeys.Button.X)
                .whenPressed(new InstantCommand(() -> isRed = !isRed));

        Button shootButton = driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER);
        shootButton.whenHeld(shooter.shootToHive(this::getHiveDistance));

        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .or(shootButton.and(new Trigger(this::isReadyToShoot)))
                .whenActive(indexer.forward())
                .whenInactive(indexer.stop());
    }

    @Override
    public void run() {
        super.run();
        telemetry.addData("Alliance", isRed ? "Red" : "Blue");
        telemetry.addData("Heading", drive.getHeadingDegrees());
        telemetry.addData("Hive Distance", getHiveDistance());
        telemetry.addData("Ready To Shoot", isReadyToShoot());
        telemetry.update();
    }

    @Override
    public void end() {
        if (vision != null) {
            vision.close();
        }
    }

    // Use the cell on our half of the field
    private double getHiveX() {
        return drive.getPose().getX() > 0 ? AUDIENCE_CELL_X : SCORING_CELL_X;
    }

    private double getHiveY() {
        return isRed ? RED_HIVE_Y : BLUE_HIVE_Y;
    }

    private double getHiveAngle() {
        Pose2d robot = drive.getPose();
        return turret.autoAim(robot.getX(), robot.getY(), drive.getHeadingRadians(),
                getHiveX(), getHiveY());
    }

    private double getHiveDistance() {
        Pose2d robot = drive.getPose();
        return Math.hypot(getHiveX() - robot.getX(), getHiveY() - robot.getY());
    }

    private boolean isReadyToShoot() {
        return turret.isAtTarget(AIM_TOLERANCE_DEGREES) && shooter.isAtTargetVelocity();
    }
}
