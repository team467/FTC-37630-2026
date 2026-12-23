package org.firstinspires.ftc.teamcode.mechanisms.Turret;

public class TurretConstants {
    public static final double TICKS_PER_REV = 312;
    public static final double TURRET_GEAR_RATIO = 4.1;

    public static final double kP = 0.8;
    public static final double kD = 0.05;
    public static final double kF_chassis = 0.15;

    public static final double VELOCITY_TOLERANCE = 75;
    public static final double GEAR_RATIO = 19.2;

    // Shooting
    public static final double TARGET_RPM = 25;
    public static final double RPM_TOLERANCE_PERCENT = 0.15; // within 15% of the target

    // Aiming
    public static final boolean CAMERA_ON_TURRET = true; // false if the camera is on the robot body
    public static final boolean TURRET_INVERTED = false; // flip if the turret turns away from the tag
    public static final double AIM_TOLERANCE_DEGREES = 3;
    public static final double MAX_TURRET_ANGLE_DEGREES = 90; // each way from the starting position
    public static final double MAX_TURRET_POWER = 0.5;

}
