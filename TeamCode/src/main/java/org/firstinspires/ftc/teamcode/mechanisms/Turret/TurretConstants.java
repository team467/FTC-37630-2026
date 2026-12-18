package org.firstinspires.ftc.teamcode.mechanisms.Turret;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

public class TurretConstants {
    public static final double TICKS_PER_REV = 312;
    public static final double TURRET_GEAR_RATIO = 4.1;

    public static final double kP = 0.8;
    public static final double kD = 0.05;
    public static final double kF_chassis = 0.15;

    public static final double VELOCITY_TOLERANCE = 75;
    public static final double GEAR_RATIO = 19.2;
    private MotorEx turretMotor;
    private MotorEx shooterMotor;
    private double targetVelocityTPS = 0;



    private static final double TICKS_PER_RADIAN = (TICKS_PER_REV * TURRET_GEAR_RATIO) / (2.0 * Math.PI);

    private static final double MIN_ANGLE_RAD = Math.toRadians(-135);
    private static final double MAX_ANGLE_RAD = Math.toRadians(135);
    private static final double kI = 0;
    private static final double kF_Chassis = 0.15;

    private double lastError = 0.0;
    private double integralSum = 0.0;
    private double targetAngleRad = 0.0;
    private double virtualDistanceInches = 0.0;
    private static final double MAX_I_SUM = 1.0;

}
