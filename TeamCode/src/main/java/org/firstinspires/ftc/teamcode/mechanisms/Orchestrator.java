package org.firstinspires.ftc.teamcode.mechanisms;

import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.TARGET_RPM;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;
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
    private static final double AIM_TOLERANCE = Math.toRadians(3);
    private static final double MAX_TURRET_ANGLE = Math.toRadians(90);
    private static final boolean CAMERA_ON_TURRET = true;

    private Drive drive;
    private Turret turret;
    private Shooter shooter;
    private Vision vision;

    private double turretTargetAngle = 0;

    @Override
    public void initialize() {
        drive = new Drive();
        drive.init(hardwareMap, telemetry);

        turret = new Turret();
        turret.init(hardwareMap);

        shooter = new Shooter(hardwareMap, telemetry);

        Intake intake = new Intake(hardwareMap, telemetry);
        Indexer indexer = new Indexer(hardwareMap, telemetry);
        vision = new Vision(hardwareMap);

        GamepadEx driver = new GamepadEx(gamepad1);

        drive.setDefaultCommand(drive.driveFieldRelative(
                () -> gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> gamepad1.right_stick_x
        ));

        driver.getGamepadButton(GamepadKeys.Button.A)
                .toggleWhenPressed(intake.startMotor(), intake.stopMotor());

        driver.getGamepadButton(GamepadKeys.Button.B)
                .toggleWhenPressed(intake.startServos(), intake.stopServos());

        turret.setDefaultCommand(turret.moveToAngle(this::getTurretAngle));

        Button rightBumper = driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER);
        rightBumper
                .whenPressed(shooter.shootAtRPM(TARGET_RPM))
                .whenReleased(shooter.stop());

        // Feed with left bumper, or automatically while right bumper is held and we are ready
        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .or(rightBumper.and(new Trigger(this::isReadyToShoot)))
                .whenActive(indexer.forward())
                .whenInactive(indexer.stop());
    }

    private double getTurretAngle() {
        if (isHiveVisible()) {
            turretTargetAngle = Math.toRadians(vision.getHiveAngle());
            if (CAMERA_ON_TURRET) {
                turretTargetAngle += turret.getCurrentAngleRadians();
            }
        }

        return Range.clip(turretTargetAngle, -MAX_TURRET_ANGLE, MAX_TURRET_ANGLE);
    }

    private boolean isHiveVisible() {
        return vision.getHiveDistance() > 0;
    }

    private boolean isAimed() {
        return isHiveVisible()
                && Math.abs(turretTargetAngle - turret.getCurrentAngleRadians()) <= AIM_TOLERANCE;
    }

    private boolean isReadyToShoot() {
        return isAimed()
                && Math.abs(Math.abs(shooter.getRPM()) - TARGET_RPM) <= RPM_TOLERANCE;
    }

    @Override
    public void run() {
        super.run();
        telemetry.addData("Heading", drive.getHeadingDegrees());
        telemetry.addData("Turret Aimed", isAimed());
        telemetry.update();
    }

    @Override
    public void end() {
        if (vision != null) {
            vision.close();
        }
    }
}
