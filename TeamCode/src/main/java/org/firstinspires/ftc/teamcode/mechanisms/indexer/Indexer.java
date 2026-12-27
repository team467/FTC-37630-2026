package org.firstinspires.ftc.teamcode.mechanisms.indexer;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Indexer extends SubsystemBase {

    private final Motor treadmillMotor;
    private final Telemetry telemetry;

    public Indexer(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        treadmillMotor = new Motor(hardwareMap, IndexerConstants.TREADMILL_MOTOR_NAME);
        treadmillMotor.setRunMode(Motor.RunMode.RawPower);
    }

    public Command forward() {
        return run(() -> treadmillMotor.set(IndexerConstants.TREADMILL_POWER));
    }

    public Command stop() {
        return run(() -> treadmillMotor.stopMotor());
    }

    @Override
    public void periodic() {
        telemetry.addData("Indexer Power", treadmillMotor.get());
    }
}
