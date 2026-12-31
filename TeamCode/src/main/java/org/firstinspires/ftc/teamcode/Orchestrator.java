package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterConstants.TARGET_RPM;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.button.Button;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.mechanisms.turret.Turret;
import org.firstinspires.ftc.teamcode.mechanisms.turret.turret;
import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.vision.Vision;

@TeleOp(name = "Orchestrator")
public class Orchestrator extends CommandOpMode {

        private static final double RPM_TOLERANCE = 15;
        private static final double AIM_TOLERANCE_DEGREES = 3;

        private Drive drive;
        private Turret turret;
        private Shooter shooter;
        private Vision vision;

        @Override
        public void initialize() {
                drive = new Drive();
                drive.init(hardwareMap, telemetry);

                turret = new Turret(hardwareMap, drive::getPose, telemetry);

                shooter = new Shooter(hardwareMap, telemetry, drive);
                Intake intake = new Intake(hardwareMap, telemetry);
                Indexer indexer = new Indexer(hardwareMap, telemetry);
                vision = new Vision(hardwareMap, drive::setPose);

                GamepadEx driver = new GamepadEx(gamepad1);

                drive.setDefaultCommand(drive.driveFieldRelative(
                                () -> gamepad1.left_stick_y,
                                () -> -gamepad1.left_stick_x,
                                () -> gamepad1.right_stick_x));

                turret.setDefaultCommand(turret.aimToHive());

                driver.getGamepadButton(GamepadKeys.Button.A)
                                .toggleWhenPressed(intake.intake());

                driver.getGamepadButton(GamepadKeys.Button.B)
                                .whenPressed(intake.flowerIntake(true))
                                .whenReleased(intake.flowerIntake(false));

                Button shootButton = driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER);
                shootButton
                                .whenPressed(shooter.shootAtRPM(TARGET_RPM))
                                .whenReleased(shooter.stop());

                driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                                .or(shootButton.and(new Trigger(this::isReadyToShoot)))
                                .whenActive(indexer.forward())
                                .whenInactive(indexer.stop());

                driver.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                                .whenPressed(() -> HivePosition.setAlliance(HivePosition.Alliance.BLUE));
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

        private boolean isReadyToShoot() {
                return turret.isAtTarget(AIM_TOLERANCE_DEGREES)
                                && shooter.isAtTargetVelocity();
        }
}
