package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.paths.Path;

import static org.firstinspires.ftc.teamcode.autos.AutosConstants.INTAKE_GARDEN_MS;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.SHOOT_MS;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.TIP_MS;
import static org.firstinspires.ftc.teamcode.autos.AutosConstants.INTAKE_FLOWER_MS;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;

public abstract class EvinV4_Route extends AutonomousOpModeTemplate {
    protected abstract AutonomousOpModeTemplate opMode();
    protected abstract byte alliance();
    protected abstract Path collectPrep();
    protected abstract Path farFlower();
    protected abstract Path collectPrep_2();
    protected abstract Path garden();
    protected abstract Path collectPrep_3();
    protected abstract Path collect();
    protected abstract Path closeFlower();
    protected abstract Path collectPrep_4();
    protected abstract Path park();

    private Command aim(Cell cell) {
        return cell.alliance(alliance()).aim(opMode());
    }

    {
        route =
            follower -> new SequentialCommandGroup(
                aim(Cell.AUDIENCE_SIDE_RED),
                new ParallelCommandGroup(
                    new FollowPathCommand(follower, collectPrep()),
                    new WaitCommand(3 * SHOOT_MS + TIP_MS)
                ),
                aim(Cell.SCORING_SIDE_RED),
                new ParallelCommandGroup(
                    new SequentialCommandGroup(
                        new ParallelCommandGroup(
                            new FollowPathCommand(follower, farFlower()),
                            flowerIntake(true, 0.9)
                        ),
                        new WaitCommand(INTAKE_FLOWER_MS),
                        new ParallelCommandGroup(
                            new FollowPathCommand(follower, collectPrep_2()),
                            flowerIntake(false, 0.1)
                        )
                    ),
                    new SequentialCommandGroup(
                        new WaitUntilCommand(opMode().canShoot),
                        new WaitCommand(8 * SHOOT_MS + TIP_MS)
                    )
                ),
                aim(Cell.AUDIENCE_SIDE_RED),
                new ParallelCommandGroup(
                    new SequentialCommandGroup(
                        new FollowPathCommand(follower, garden()),
                        new WaitCommand(INTAKE_GARDEN_MS),
                        new FollowPathCommand(follower, collectPrep_3())
                    ),
                    new SequentialCommandGroup(
                        new WaitUntilCommand(opMode().canShoot),
                        new WaitCommand(8 * SHOOT_MS + TIP_MS)
                    )
                ),
                aim(Cell.SCORING_SIDE_RED),
                new ParallelCommandGroup(
                    new FollowPathCommand(follower, collect()),
                    new SequentialCommandGroup(
                        new WaitUntilCommand(opMode().canShoot),
                        new WaitCommand(4 * SHOOT_MS)
                    )
                ),
                new ParallelCommandGroup(
                    new FollowPathCommand(follower, closeFlower()),
                    flowerIntake(true, 0.9)
                ),
                new WaitCommand(INTAKE_FLOWER_MS),
                new ParallelCommandGroup(
                    new FollowPathCommand(follower, collectPrep_4()),
                    flowerIntake(false, 0.1),
                    new SequentialCommandGroup(
                        new WaitUntilCommand(opMode().canShoot),
                        new WaitCommand(4 * SHOOT_MS + TIP_MS)
                    )
                ),
                aim(Cell.AUDIENCE_SIDE_RED),
                new FollowPathCommand(follower, park())
            );
    }
}
