package org.firstinspires.ftc.teamcode.mechanisms;

import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.TARGET_RPM;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.button.Button;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret;
import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.vision.Vision;

@TeleOp(name = "Orchestrator")
public class Orchestrator extends CommandOpMode {

    private static final double RPM_TOLERANCE = TARGET_RPM * 0.15;
    private static final double AIM_TOLERANCE_DEGREES = 3;
    private static final double TAG_TIMEOUT_SECONDS = 0.5;

    private Drive drive;
    private Turret turret;
    private Shooter shooter;
    private Vision vision;

    private final ElapsedTime timeSinceTag = new ElapsedTime();
    private double turretTarget = 0;

    @Override
    public void initialize() {
        // Turret first and vision last so the turret gets fresh tags
        turret = new Turret();
        turret.init(hardwareMap);

        drive = new Drive();
        drive.init(hardwareMap, telemetry);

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

        turret.setDefaultCommand(turret.moveToAngle(this::getTurretTarget));

        // Both need the intake, so run in order
        driver.getGamepadButton(GamepadKeys.Button.A)
                .toggleWhenPressed(
                        intake.startMotor().withTimeout(50).andThen(intake.startServos()),
                        intake.stopMotor().withTimeout(50).andThen(intake.stopServos())
                );

        Button shootButton = driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER);
        shootButton
                .whenPressed(shooter.shootAtRPM(TARGET_RPM))
                .whenReleased(shooter.stop());

        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .or(shootButton.and(new Trigger(this::isReadyToShoot)))
                .whenActive(indexer.forward())
                .whenInactive(indexer.stop());
    }

    @Override
    public void run() {
        super.run();
        telemetry.addData("Heading", drive.getHeadingDegrees());
        telemetry.addData("Ready To Shoot", isReadyToShoot());
        telemetry.update();
    }

    @Override
    public void end() {
        if (vision != null) {
            vision.close();
        }
    }

    private double getTurretTarget() {
        if (vision.getHiveDistance() > 0) {
            turretTarget = turret.getCurrentAngleRadians() + Math.toRadians(vision.getHiveAngle());
            timeSinceTag.reset();
        }
        return turretTarget;
    }

    private boolean isReadyToShoot() {
        return timeSinceTag.seconds() < TAG_TIMEOUT_SECONDS
                && turret.isAtTarget(AIM_TOLERANCE_DEGREES)
                && Math.abs(Math.abs(shooter.getRPM()) - TARGET_RPM) <= RPM_TOLERANCE;
    }
}
