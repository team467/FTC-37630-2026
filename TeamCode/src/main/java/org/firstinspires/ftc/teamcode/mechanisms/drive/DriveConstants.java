package org.firstinspires.ftc.teamcode.mechanisms.drive;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

public class DriveConstants {
    // Methods Constants
    public static final double DRIVE_SPEED = 1.0;
    public static final double TURN_SPEED = 1.0;
    private static final double X_OFFSET_MM = 152.4;
    private static final double Y_OFFSET_MM = 57.15;
    private static final GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    // Command Constants
    public static double DRIVE_KP = 0.1;
    public static double DRIVE_KI = 0.0;
    public static double DRIVE_KD = 0;


}
