package org.firstinspires.ftc.teamcode.mechanisms.turret;

public class TurretConstants {
    public static final double kP = 0.1;
    public static final double kD = 0;


    public static final double TURRET_OFFSET_X = 0.0;
    public static final double TURRET_OFFSET_Y = 0.0;

    public static final double TICKS_PER_REV = 312;
    public static final double TURRET_GEAR_RATIO = 4.1;
    public static final double TURRET_ANGLE_LIMIT = Math.toRadians(135.0);
    static final double TICKS_PER_RADIAN = (TICKS_PER_REV * TURRET_GEAR_RATIO) / (2.0 * Math.PI);
}
