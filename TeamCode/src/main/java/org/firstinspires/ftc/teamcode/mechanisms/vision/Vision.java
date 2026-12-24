package org.firstinspires.ftc.teamcode.mechanisms.vision;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

public final class Vision implements AutoCloseable {

    private static final String CAMERA_NAME = "webcam";

    private static final long DETECTION_TIMEOUT_NANOS = 250_000_000L;

    private final AprilTagProcessor processor;
    private final VisionPortal portal;

    private static final int[] RED_LIST = {
            30, 31, 32, 33,  // Far-side red cell
            34, 35, 36, 37   // Audience-side red cell
    };

    private static final int[] BLUE_LIST = {
            42, 43, 44, 45,  // Far-side blue cell
            38, 39, 40, 41   // Audience-side blue cell
    };

    private static final Set<Integer> ALLOWED_TAG_IDS = new HashSet<>();

    static {
        for (int id : RED_LIST) ALLOWED_TAG_IDS.add(id);
        for (int id : BLUE_LIST) ALLOWED_TAG_IDS.add(id);
    }

    private AprilTagDetection lastDetection;
    private long lastDetectionNanos;

    public Vision(HardwareMap hardwareMap) {
        processor = new AprilTagProcessor.Builder()
                .setOutputUnits(
                        DistanceUnit.INCH,
                        AngleUnit.DEGREES
                )
                .build();

        portal = new VisionPortal.Builder()
                .setCamera(
                        hardwareMap.get(
                                WebcamName.class,
                                CAMERA_NAME
                        )
                )
                .setCameraResolution(new Size(640, 480))
                .enableLiveView(true)
                .addProcessor(processor)
                .build();
    }

    public AprilTagDetection getBestDetection() {
        List<AprilTagDetection> detections =
                processor.getDetections();

        long now = System.nanoTime();
        AprilTagDetection best = null;

        for (AprilTagDetection detection : detections) {
            if (detection.ftcPose == null ||
                    !(detection instanceof AprilTagSingleDetection) ||
                    !ALLOWED_TAG_IDS.contains(((AprilTagSingleDetection) detection).id)) {
                continue;
            }

            if (best == null ||
                    detection.ftcPose.range < best.ftcPose.range) {
                best = detection;
            }
        }

        if (best != null) {
            lastDetection = best;
            lastDetectionNanos = now;
            return best;
        }

        if (lastDetection != null &&
                now - lastDetectionNanos <= DETECTION_TIMEOUT_NANOS) {
            return lastDetection;
        }

        return null;
    }

    public double getHiveDistance() {
        AprilTagDetection detection = getBestDetection();

        if (detection == null) {
            return -1;
        }

        return detection.ftcPose.range;
    }

    public double getHiveAngle() {
        AprilTagDetection detection = getBestDetection();

        if (detection == null) {
            return -1;
        }

        return detection.ftcPose.bearing;
    }
    
    @Override
    public void close() {
        portal.close();
    }
}
