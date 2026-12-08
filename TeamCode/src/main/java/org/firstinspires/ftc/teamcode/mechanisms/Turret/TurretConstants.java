package org.firstinspires.ftc.teamcode.mechanisms.Turret;

public class TurretConstants {
    public static final double TICKS_PER_REV = 312;
    public static final double TURRET_GEAR_RATIO = 4.1;

    public static final double MIN_ANG = Math.toRadians(-135); // Minimum Angle (Radians)
    public static final double MAX_ANG = Math.toRadians(135); // Maximum Angle (Radians)

    public static final double kP = 0.8;
    public static final double kD = 0.05;
    public static final double kF_chassis = 0.15;

    public static final double VEL_TOL = 75;
    public static final double GEAR_RATIO = 19.2;
}
