package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret;
import org.firstinspires.ftc.teamcode.mechanisms.drive.Drive;
import org.firstinspires.ftc.teamcode.mechanisms.indexer.Indexer;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret;
import org.firstinspires.ftc.teamcode.mechanisms.vision.Vision;

@TeleOp(name = "Orchestrator")
public class Orchestrator extends OpMode {

    private static final double TARGET_RPM = 25;
    private static final double RPM_TOLERANCE = 75;

    private Drive drive;
    private Turret turret;
    private Vision vision;
    private Intake intake;
    private Turret turret;

    private boolean lastDpadDown = false;
    private double aimAngleRad = Double.NaN;

    private boolean intakeOn = false;
    private boolean lastA = false;

    private boolean shooterOn = false;
    private boolean lastRightBumper = false;

    private boolean indexerRunning = false;

    private double turretTargetRPM = 0;

    @Override
    public void init() {
        drive.init(hardwareMap, telemetry);
        indexer = new Indexer(hardwareMap, telemetry);
        shooter.init(hardwareMap);

        intake = new Intake(hardwareMap);
        turret = new Turret();
        turret.init();
        vision = new Vision(hardwareMap, drive::setPose);

        telemetry.addLine("SuperOpMode initialized");
        telemetry.update();
    }

    @Override
    public void loop() {

        vision.update();

        drive.driveFieldRelative(
                gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );

        // Intake toggle (press detection)
        if (gamepad1.a && !lastA) {
            intakeOn = !intakeOn;
        }

        lastA = gamepad1.a;

        if (intakeOn) {
            intake.runMotor();
            intake.runServos();
        } else {
            intake.stopMotor();
            intake.stopServos();
        }

        // Shooter toggle (press detection)
        if (gamepad1.right_bumper && !lastRightBumper) {
            shooterOn = !shooterOn;

            if (shooterOn) {
                shooter.shootAtRPM(TARGET_RPM);
            } else {
                shooter.stop();
            }
        }

        if (shooterOn) {
            shooter.update();
        }

        lastRightBumper = gamepad1.right_bumper;

        // Turret auto-aim: hold dpad_down to track the hive
        if (gamepad1.dpad_down) {
            aimAngleRad = turret.autoAim(vision);

            if (!Double.isNaN(aimAngleRad)) {
                turret.moveToAngle(aimAngleRad);
            }
        } else if (lastDpadDown) {
            turret.stopMotor();
        }

        lastDpadDown = gamepad1.dpad_down;

        // Shooter readiness
        double currentRPM = shooter.getRPM();

        boolean shooterReady =
                shooterOn &&
                        Math.abs(currentRPM - TARGET_RPM) <= SHOOTER_TOLERANCE_RPM;

        // Indexer: manual control OR automatic feeding
        boolean indexerOn = gamepad1.left_bumper || shooterReady;

        // Only ONE indexer command per loop
        if (indexerOn != indexerRunning) {
            (indexerOn ? indexer.start() : indexer.stop()).schedule();
            indexerRunning = indexerOn;
        }

        CommandScheduler.getInstance().run();

        // Telemetry
        telemetry.addData("Drive Mode", "FIELD CENTRIC");

        telemetry.addData(
                "Heading",
                "%.1f degrees",
                drive.getHeadingDegrees()
        );

        telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
        telemetry.addData("Shooter", shooterOn ? "ON" : "OFF");
        telemetry.addData("Shooter Ready", shooterReady);
        telemetry.addData("Indexer", indexerOn ? "ON" : "OFF");

        telemetry.addData("Shooter RPM", "%.0f RPM", currentRPM);

        GamepadEx driver = new GamepadEx(gamepad1);

        drive.setDefaultCommand(Commands.runEnd(
                () -> drive.driveFieldRelative(
                        (double) gamepad1.left_stick_y,
                        (double) -gamepad1.left_stick_x,
                        (double) gamepad1.right_stick_x
                ),
                drive::stop,
                drive
        ));

        driver.getGamepadButton(GamepadKeys.Button.A)
                .toggleWhenPressed(intake.startMotor(), intake.stopMotor());

        driver.getGamepadButton(GamepadKeys.Button.B)
                .toggleWhenPressed(intake.startServos(), intake.stopServos());

        Command turretOn = Commands.startEnd(
                () -> {
                    turretTargetRPM = TARGET_RPM;
                    turret.shootAtRPM(TARGET_RPM);
                },
                () -> {
                    turretTargetRPM = 0;
                    turret.stopShooter();
                }
        );
        Command turretOff = Commands.runOnce(() -> {
            turretTargetRPM = 0;
            turret.stopShooter();
        });
        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .toggleWhenPressed(turretOn, turretOff);

        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .or(new Trigger(this::isTurretAtTarget))
                .whenActive(indexer.forward())
                .whenInactive(indexer.stop());
    }

        telemetry.addData("Pose", drive.getPose());
        telemetry.addData("AprilTag Distance", vision.getHiveDistance());
        telemetry.addData("AprilTag Angle", vision.getHiveAngle());
        telemetry.addData("Aim Angle", "%.1f deg", Math.toDegrees(aimAngleRad));

    @Override
    public void run() {
        super.run();
        telemetry.addData("Heading", drive.getHeadingDegrees());
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
        intake.stopMotor();
        intake.stopServos();
        indexer.stop().schedule();
        CommandScheduler.getInstance().run();
        CommandScheduler.getInstance().cancelAll();
        shooter.stop();
        turret.stopMotor();
        vision.close();
    }
}
