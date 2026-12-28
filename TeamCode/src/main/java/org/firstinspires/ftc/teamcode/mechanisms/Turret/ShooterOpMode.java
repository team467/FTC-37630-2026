package org.firstinspires.ftc.teamcode.mechanisms.Turret;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;


@TeleOp(name = "Shooter OpMode")
public class ShooterOpMode extends LinearOpMode {
    PIDFController positionPIDF = new PIDFController(0.8, 0, 0.05, 0.15);
    private MotorEx shooterMotor;
    private static final double TICKS_PER_REV = 360;
    private static final double TURRET_GEAR_RATIO = 4.1;
    private static final double TICKS_PER_RADIAN = (TICKS_PER_REV * TURRET_GEAR_RATIO) / (2.0 * Math.PI);
    private double targetVelocityTPS = 0;
    private static final double VELOCITY_TOLERANCE = 75;
    private double virtualDistanceInches = 0.0;


    @Override
    public void runOpMode() throws InterruptedException {

        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");
        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");

        shooterMotor.setRunMode(MotorEx.RunMode.VelocityControl);
        shooterMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.FLOAT);
        shooterMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.FLOAT);
        telemetry.addData("Current", "Shooter Ready");
        telemetry.update();
    }

    @Override
    public void waitForStart() {
        super.waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpad_down) {
                shoot(20);
            } else if (gamepad1.dpad_up) {
                shoot(-20);
            } else {
                shooterMotor.resetEncoder();
            }
        }
    }


    public double getCurrentAngleRadians() {
        return shooterMotor.getCurrentPosition() / TICKS_PER_RADIAN;
    }
    public void shoot(double distance) {
        double rpm = distance;
        setVelocityRPM(rpm);
    }
    public void shootAtRPM(double rpm) {
        setVelocityRPM(rpm);
    }
    public void setVelocityRPM(double rpm) {
        double cpr = shooterMotor.getCPR();

        shooterMotor.setVelocity((Math.abs(rpm) * cpr / 60.0) * 11/10);
    }

    public double getRPM() {
        double cpr = shooterMotor.getCPR();

        return shooterMotor.getVelocity() / cpr * 60.0;

    }

    public boolean isAtTargetVelocity() {
        if (targetVelocityTPS <= 0) return false;

        return Math.abs(
                Math.abs(shooterMotor.getVelocity()) - targetVelocityTPS
        ) <= VELOCITY_TOLERANCE;
    }

    public double getTargetRPM() {
        double cpr = shooterMotor.getCPR();

        return targetVelocityTPS / cpr * 60.0;

    }
    public void stopShooter() {
        targetVelocityTPS = 0;
        shooterMotor.stopMotor();
    }
}