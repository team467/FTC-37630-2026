package org.firstinspires.ftc.teamcode.mechanisms.vision;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import java.util.List;

public final class Vision extends SubsystemBase implements AutoCloseable {

    @FunctionalInterface
    public interface RobotPoseSetter {
        void setPose(double x, double y, double headingRadians);
    }

    private static final String CAMERA_NAME = "webcam";

    private static final long DETECTION_TIMEOUT_NANOS = 8_000_000L;

    private static final double POSE_SET_MAX_RANGE_INCHES =
            DistanceUnit.INCH.fromMeters(2.0);

    private static final double FIELD_LENGTH_INCHES = 144.0;
    private static final double FIELD_WIDTH_INCHES = 144.0;
    private static final double FIELD_X_MIN = -FIELD_LENGTH_INCHES / 2.0;
    private static final double FIELD_X_MAX = FIELD_LENGTH_INCHES / 2.0;
    private static final double FIELD_Y_MIN = -FIELD_WIDTH_INCHES / 2.0;
    private static final double FIELD_Y_MAX = FIELD_WIDTH_INCHES / 2.0;

    private static final double MAX_Z_ERROR_INCHES = 12.0;

    private static final double LINEAR_STDDEV_BASELINE = 1.0;
    private static final double ANGULAR_STDDEV_BASELINE = 1.0;

    private static final double CAMERA_X = 2.0717;
    private static final double CAMERA_Y = 7.7;
    private static final double CAMERA_Z = 8.695;

    private static final double CAMERA_YAW = 0.0;
    private static final double CAMERA_PITCH = -90.0;
    private static final double CAMERA_ROLL = 0.0;

    private final AprilTagProcessor processor;
    private final VisionPortal portal;
    private final RobotPoseSetter poseSetter;

    private AprilTagDetection lastDetection;
    private long lastDetectionNanos;

    public Vision(HardwareMap hardwareMap, RobotPoseSetter poseSetter) {
        this.poseSetter = poseSetter;

        Position cameraPosition = new Position(
                DistanceUnit.INCH,
                CAMERA_X,
                CAMERA_Y,
                CAMERA_Z,
                0
        );

        YawPitchRollAngles cameraOrientation =
                new YawPitchRollAngles(
                        AngleUnit.DEGREES,
                        CAMERA_YAW,
                        CAMERA_PITCH,
                        CAMERA_ROLL,
                        0
                );

        processor = new AprilTagProcessor.Builder()
                .setOutputUnits(
                        DistanceUnit.INCH,
                        AngleUnit.DEGREES
                )
                .setCameraPose(cameraPosition, cameraOrientation)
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

    @Override
    public void periodic() {
        List<AprilTagDetection> detections =
                processor.getFreshDetections();

        if (detections == null) {
            return;
        }

        AprilTagDetection best = null;
        AprilTagDetection bestPoseDetection = null;
        double bestPoseStdDev = Double.POSITIVE_INFINITY;

        for (AprilTagDetection detection : detections) {
            if (detection.ftcPose == null) {
                continue;
            }

            double range = detection.ftcPose.range;

            if (!Double.isFinite(range) || range <= 0) {
                continue;
            }

            if (best == null ||
                    range < best.ftcPose.range) {
                best = detection;
            }

            if (detection.robotPose == null ||
                    range > POSE_SET_MAX_RANGE_INCHES ||
                    !acceptPose(detection)) {
                continue;
            }

            double stdDev = poseStdDev(range);

            if (bestPoseDetection == null ||
                    stdDev < bestPoseStdDev) {
                bestPoseDetection = detection;
                bestPoseStdDev = stdDev;
            }
        }

        if (best != null) {
            lastDetection = best;
            lastDetectionNanos = System.nanoTime();
        }

        if (bestPoseDetection != null) {
            maybeSetRobotPose(bestPoseDetection);
        }
    }

    private boolean acceptPose(AprilTagDetection detection) {
        Position position = detection.robotPose
                .getPosition()
                .toUnit(DistanceUnit.INCH);

        double x = position.x;
        double y = position.y;
        double z = position.z;

        if (!Double.isFinite(x) ||
                !Double.isFinite(y) ||
                !Double.isFinite(z) ||
                Math.abs(z) > MAX_Z_ERROR_INCHES ||
                x < FIELD_X_MIN ||
                x > FIELD_X_MAX ||
                y < FIELD_Y_MIN ||
                y > FIELD_Y_MAX) {
            return false;
        }

        return true;
    }

    private double poseStdDev(double rangeInches) {
        double stdDevFactor = Math.pow(rangeInches, 2.0);
        return Math.max(
                LINEAR_STDDEV_BASELINE * stdDevFactor,
                ANGULAR_STDDEV_BASELINE * stdDevFactor
        );
    }

    public AprilTagDetection getBestDetection() {
        if (lastDetection != null &&
                System.nanoTime() - lastDetectionNanos
                        <= DETECTION_TIMEOUT_NANOS) {
            return lastDetection;
        }

        return null;
    }

    private void maybeSetRobotPose(AprilTagDetection detection) {
        if (poseSetter == null ||
                detection.robotPose == null) {
            return;
        }

        Position position = detection.robotPose
                .getPosition()
                .toUnit(DistanceUnit.INCH);

        double x = position.x;
        double y = position.y;

        double heading = detection.robotPose
                .getOrientation()
                .getYaw(AngleUnit.RADIANS);

        if (!Double.isFinite(x) ||
                !Double.isFinite(y) ||
                !Double.isFinite(heading)) {
            return;
        }

        // poseSetter.setPose(x, y, heading);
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