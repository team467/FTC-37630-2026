package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

public class HivePosition {
    public enum Alliance {
        RED,BLUE
    }

    public double x;
    public double z;
    public double y;

    public static void setAlliance(Alliance alliance) {
        HivePosition.alliance = alliance;
    }

    public HivePosition(double x, double z, double y) {
        this.x = x;
        this.z = z;
        this.y = y;
    }

    private static final HivePosition redHive = new HivePosition(-12.0, 0.0, 44.0);
    private static final HivePosition blueHive = new HivePosition(12.0, 0.0, 44.0);

    private static Alliance alliance = Alliance.RED;
    private static final double TILE_SIZE = 24.0; // inches

    public static HivePosition getHivePosition() {
        if (alliance == Alliance.RED) {
            return redHive;
        } else {
            return blueHive;
        }
    }
}
