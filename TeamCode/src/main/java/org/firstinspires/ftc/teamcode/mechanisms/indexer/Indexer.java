package org.firstinspires.ftc.teamcode.mechanisms.indexer;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Indexer extends SubsystemBase {

    private DcMotor treadmillMotor;
    private Telemetry telemetry;

    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        treadmillMotor = hwMap.get(DcMotor.class, IndexerConstants.TREADMILL_MOTOR_NAME);
        treadmillMotor.setPower(0);
    }

    public void setPower(double power) {
        treadmillMotor.setPower(power);
    }

    public void forward() {
        treadmillMotor.setPower(IndexerConstants.TREADMILL_POWER);
    }

    public void reverse() {
        treadmillMotor.setPower(IndexerConstants.TREADMILL_REVERSE_POWER);
    }

    public void stop() {
        treadmillMotor.setPower(0);
    }

    public void indexerLoop(boolean on) {
        if (on) {
            forward();
        } else {
            stop();
        }

        telemetry.addData("Indexer Running", on);
        telemetry.addData("Indexer Power", treadmillMotor.getPower());
    }

    public void indexerLoop(boolean forward, boolean reverse) {
        if (forward) {
            forward();
            telemetry.addData("Indexer State", "FORWARD");
        } else if (reverse) {
            reverse();
            telemetry.addData("Indexer State", "REVERSE");
        } else {
            stop();
            telemetry.addData("Indexer State", "STOPPED");
        }
        telemetry.addData("Indexer Power", treadmillMotor.getPower());
    }
}
