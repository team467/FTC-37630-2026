package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.math.Pose;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;

public enum Cell {
    AUDIENCE_SIDE_RED(57.7, 51.6),
    SCORING_SIDE_RED(57.8, 87),
    AUDIENCE_SIDE_BLUE(84.03, 51.3),
    SCORING_SIDE_BLUE(84.04, 87);

    private final double x;
    private final double y;

    Cell(double x, double y) { this.x = x; this.y = y; }

    public double x() { return this.x; }

    public double y() { return this.y; }

    public Cell alliance(byte alliance) {
        if (alliance == 0) {
            if (this == AUDIENCE_SIDE_BLUE) { return AUDIENCE_SIDE_RED; }
            else if (this == SCORING_SIDE_BLUE) { return SCORING_SIDE_RED; }
        }
        if (this == AUDIENCE_SIDE_RED) { return AUDIENCE_SIDE_BLUE; }
        else if (this == SCORING_SIDE_RED) { return SCORING_SIDE_BLUE; }
        else { return this; }
    }

    public Command aim(AutonomousOpModeTemplate opMode) { return new InstantCommand(() -> {
        opMode.targetCell = this;
        opMode.targetX = this.x;
        opMode.targetY = this.y;
    });}

    public boolean canSee(Pose robot) {
        double shooterX = robot.x() + 3.137269 * Math.cos(robot.heading());
        double shooterY = robot.y() + 3.137269 * Math.sin(robot.heading());
        if (this == AUDIENCE_SIDE_BLUE || this == SCORING_SIDE_BLUE) { shooterX = 141.5 - shooterX; }
        if (this == SCORING_SIDE_RED || this == SCORING_SIDE_BLUE) { shooterY = 141.5 - shooterY; }
        if (shooterX < 49.2) { return shooterY <= 23 * shooterX / 191 + 43; }
        if (shooterX <= 66.4) { return shooterY <= 49.4; }
        return shooterY <= -23 * shooterX / 191 + 57;
    }
}
