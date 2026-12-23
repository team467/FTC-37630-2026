package org.firstinspires.ftc.teamcode.mechanisms.Turret;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret.kF_Chassis;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.Turret.kI;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.TurretConstants.kD;
import static org.firstinspires.ftc.teamcode.mechanisms.Turret.TurretConstants.kP;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;


@TeleOp(name = "Shooter OpMode")
public class ShooterOpMode extends LinearOpMode {
    PIDFController positionPIDF = new PIDFController(kP, kI, kD, kF_Chassis);
    private MotorEx shooterMotor;
    private double targetVelocityTPS = 0;
    private static final double VELOCITY_TOLERANCE = 75;
    private static final double TICKS_PER_REV = 312;
    private double virtualDistanceInches = 0.0;





    @Override
    public void runOpMode() throws InterruptedException {
        PIDFController positionPIDF = new PIDFController(kP, kI, kD, kF_Chassis);
        shooterMotor = new MotorEx(hardwareMap, "shooterMotor");
        shooterMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.FLOAT);
        shooterMotor.setRunMode(MotorEx.RunMode.VelocityControl);
        shooterMotor.setVeloCoefficients(1.1, 0, 0);
        telemetry.addData("Current","Shooter Ready");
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
            }else {
                shooterMotor.resetEncoder();
            }
        }
    }
}