package org.firstinspires.ftc.teamcode.autos;

public class AutosConstants {
    public static final long INTAKE_FLOWER_MS = 2000;
    /* How long it takes to go from command to all flower pollen connected intaked enough to start
    moving, in milliseconds. */
    public static final long INTAKE_GARDEN_MS = 200;
    /* How long it takes to go from command to all pollen from garden intaked enough to start
    moving, in milliseconds. */
    public static final long SHOOT_MS = 667;
    /* How long it takes to go from one pollen shot to next pollen shot, in milliseconds. */
    public static final long TIP_MS = 2000;
    /* How long it takes to go from command for last pollen to tipped pollen touching mat, in
    milliseconds. */

    // Auto5
    public static final long FINISH_SHOTS_MS = 100;
    /* How long to wait after a sweep for the last shots to leave, in milliseconds. */
    public static final long FINISH_SCOOP_MS = 250;
    /* How long to wait after the scoop for the intake to finish, in milliseconds. */
    public static final long FINISH_TIP_MS = 700;
    /* How long to wait after backing up for the hive to tip, in milliseconds. */
    public static final double MAX_TURRET_DEGREES = 90;
    /* How far the turret can safely turn left or right from straight ahead. */
    public static final double AIM_TOLERANCE_DEGREES = 5;
    /* How close to the target the turret has to be before we shoot. */
}
