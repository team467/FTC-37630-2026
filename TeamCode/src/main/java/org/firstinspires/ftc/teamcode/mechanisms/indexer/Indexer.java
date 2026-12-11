package org.firstinspires.ftc.teamcode.mechanisms.indexer;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Indexer {

    private CRServo treadmillServo;
    private Telemetry telemetry;

    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        treadmillServo = hwMap.get(CRServo.class, IndexerConstants.treadmillServoName);
        treadmillServo.setPower(0);
    }

    public void setPower(double power) {
        treadmillServo.setPower(power);
    }

    public void forward() {
        treadmillServo.setPower(IndexerConstants.treadmillPower);
    }

    public void reverse() {
        treadmillServo.setPower(IndexerConstants.treadmillReversePower);
    }

    public void stop() {
        treadmillServo.setPower(0);
    }

    public void indexerLoop(boolean on) {
        if (on) {
            forward();
        } else {
            stop();
        }

        telemetry.addData("Indexer Running", on);
        telemetry.addData("Indexer Power", treadmillServo.getPower());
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
        telemetry.addData("Indexer Power", treadmillServo.getPower());
    }
}