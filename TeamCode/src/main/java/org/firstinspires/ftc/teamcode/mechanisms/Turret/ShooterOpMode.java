package org.firstinspires.ftc.teamcode.mechanisms.Turret;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret.kF_Chassis;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret.kI;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.TurretConstants.kD;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.TurretConstants.kP;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;


@TeleOp(name = "Shooter OpMode")
public class ShooterOpMode extends LinearOpMode {
    private MotorEx turretMotor;
    PIDFController positionPIDF = new PIDFController(kP, kI, kD, kF_Chassis);
    private MotorEx shooterMotor;
    private static final double TICKS_PER_REV = 360;
    private static final double TURRET_GEAR_RATIO = 4.1;
    private static final double TICKS_PER_RADIAN = (TICKS_PER_REV * TURRET_GEAR_RATIO) / (2.0 * Math.PI);
    private double targetVelocityTPS = 0;
    private static final double VELOCITY_TOLERANCE = 75;
    private double virtualDistanceInches = 0.0;


    @Override
    public void runOpMode() throws InterruptedException {
        PIDFController positionPIDF = new PIDFController(kP, kI, kD, kF_Chassis);
        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");
        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");

        shooterMotor.setRunMode(MotorEx.RunMode.VelocityControl);
        shooterMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.FLOAT);
        shooterMotor.setVeloCoefficients(1.1, 0, 0);
        shooterMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.FLOAT);
        telemetry.addData("Current", "Shooter Ready");
        telemetry.update();
    }

    @Override
    public void waitForStart() {
        super.waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpad_down) {
                shooterMotor.set(0.5);
            } else if (gamepad1.dpad_up) {
                shooterMotor.set(-0.5);
            } else {
                shooterMotor.resetEncoder();
            }
        }
    }

    public void shoot(double robotX, double robotY, double robotHeading, double hiveX, double hiveY) {
        double angle = Math.atan2(hiveY - robotY, hiveX - robotX);
        moveToAngle(angle);

        double distance = Math.sqrt(Math.pow(robotX - hiveX, 2) + Math.pow(robotY - hiveY, 2));
        shoot(distance);
    }
    public double getCurrentAngleRadians() {
        return turretMotor.getCurrentPosition() / TICKS_PER_RADIAN;
    }
    public void moveToAngle(double angle) {
        double currentAngle = getCurrentAngleRadians();
        double power = positionPIDF.calculate(currentAngle, angle);
        turretMotor.set(Range.clip(power, -1.0, 1.0));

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