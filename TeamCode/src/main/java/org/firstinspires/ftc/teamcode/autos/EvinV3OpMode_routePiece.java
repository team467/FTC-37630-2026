package org.firstinspires.ftc.teamcode.autos;

import static org.firstinspires.ftc.teamcode.autos.AutosConstants.INTAKE_FLOWER_MS;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.INTAKE_GARDEN_MS;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.SHOOT_MS;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.TIP_MS;

import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.Command;

import java.util.function.Function;
import com.pedropathing.follower.Follower;
import java.util.List;
import java.util.function.Supplier;
import com.pedropathing.paths.Path;

public class EvinV3OpMode_routePiece {
    private static Command routePiece(
        AutonomousOpModeTemplate opMode, Follower follower, Cell cell,
        long intakeMS, List<Supplier<Path>> paths
    ) {
        return new SequentialCommandGroup(
            cell.aim(opMode),
            new ParallelCommandGroup(
                new SequentialCommandGroup(
                    new FollowPathCommand(follower, paths.get(0).get()),
                    new WaitCommand(intakeMS),
                    new FollowPathCommand(follower, paths.get(1).get())
                ),
                new SequentialCommandGroup(
                    new WaitUntilCommand(opMode.canShoot),
                    new WaitCommand(8 * SHOOT_MS + TIP_MS)
                )
            )
        );
    }

    private static Command flowerRoutePiece(
        AutonomousOpModeTemplate opMode, Follower follower, Cell cell,
        long intakeMS, List<Supplier<Path>> paths, double onWait, double offWait
    ) {
        return new SequentialCommandGroup(
            cell.aim(opMode),
            new ParallelCommandGroup(
                new SequentialCommandGroup(
                    new ParallelCommandGroup(
                        new FollowPathCommand(follower, paths.get(0).get()),
                        opMode.flowerIntake(true, onWait)
                    ),
                    new WaitCommand(intakeMS),
                    new ParallelCommandGroup(
                        new FollowPathCommand(follower, paths.get(1).get()),
                        opMode.flowerIntake(false, offWait)
                    )
                ),
                new SequentialCommandGroup(
                    new WaitUntilCommand(opMode.canShoot),
                    new WaitCommand(8 * SHOOT_MS + TIP_MS)
                )
            )
        );
    }

    static Function<Follower, SequentialCommandGroup> opModeRoute(
        byte alliance, AutonomousOpModeTemplate opMode, List<Supplier<Path>> paths
    ) {
        return follower -> new SequentialCommandGroup(
            Cell.AUDIENCE_SIDE_RED.alliance(alliance).aim(opMode),
            new ParallelCommandGroup(
                new FollowPathCommand(follower, paths.get(0).get()),
                new WaitCommand(3 * SHOOT_MS + TIP_MS)
            ),
            flowerRoutePiece(
                opMode, follower, Cell.SCORING_SIDE_RED.alliance(alliance),
                INTAKE_FLOWER_MS, paths.subList(1, 3), 0.9, 0.1
            ),
            flowerRoutePiece(
                opMode, follower, Cell.AUDIENCE_SIDE_RED.alliance(alliance),
                INTAKE_FLOWER_MS, paths.subList(3, 5), 0.9, 0.1
            ),
            routePiece(
                opMode, follower, Cell.SCORING_SIDE_RED.alliance(alliance),
                INTAKE_GARDEN_MS, paths.subList(5, 7)
            ),
            routePiece(
                opMode, follower, Cell.AUDIENCE_SIDE_RED.alliance(alliance),
                INTAKE_GARDEN_MS, paths.subList(7, 9)
            ),
            Cell.SCORING_SIDE_RED.alliance(alliance).aim(opMode),
            new FollowPathCommand(follower, paths.get(9).get())
        );
    }
}
