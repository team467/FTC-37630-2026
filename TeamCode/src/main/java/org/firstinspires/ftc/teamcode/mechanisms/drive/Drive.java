package org.firstinspires.ftc.teamcode.mechanisms.drive;

import static org.firstinspires.ftc.teamcode.mechanisms.drive.DriveConstants.DRIVE_SPEED;
import static org.firstinspires.ftc.teamcode.mechanisms.drive.DriveConstants.TURN_SPEED;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.drivebase.MecanumDrive;
import com.seattlesolvers.solverslib.geometry.Pose2d;
import com.seattlesolvers.solverslib.geometry.Rotation2d;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

public class Drive extends SubsystemBase {

    private static final double X_OFFSET_MM = 0.0;
    private static final double Y_OFFSET_MM = 0.0;

    private static final GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;

    private MecanumDrive mecanumDrive;
    private GoBildaPinpointDriver pinpoint;

    private Motor frontLeftMotor;
    private Motor frontRightMotor;
    private Motor backLeftMotor;
    private Motor backRightMotor;

    public Drive() {}

    public void init(HardwareMap hardwareMap) {

        frontLeftMotor = new Motor(hardwareMap, "frontLeftMotor");
        frontRightMotor = new Motor(hardwareMap, "frontRightMotor");
        backLeftMotor = new Motor(hardwareMap, "backLeftMotor");
        backRightMotor = new Motor(hardwareMap, "backRightMotor");

        frontLeftMotor.setRunMode(Motor.RunMode.VelocityControl);
        frontRightMotor.setRunMode(Motor.RunMode.VelocityControl);
        backLeftMotor.setRunMode(Motor.RunMode.VelocityControl);
        backRightMotor.setRunMode(Motor.RunMode.VelocityControl);

        frontLeftMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);

        mecanumDrive = new MecanumDrive(
                frontLeftMotor,
                frontRightMotor,
                backLeftMotor,
                backRightMotor
        );

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint"
        );

        pinpoint.setOffsets(X_OFFSET_MM, Y_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(POD_TYPE);

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        setPose(0, 0, 0);
    }

    public void driveFieldRelative(
            double forward,
            double strafe,
            double rotate
    ) {
        forward = -forward;
        strafe = -strafe;

        mecanumDrive.driveFieldCentric(
                -strafe * DRIVE_SPEED,
                forward * DRIVE_SPEED,
                -rotate * TURN_SPEED,
                getHeadingDegrees()
                //getHeadingRadians()
        );
    }

    public void stop() {
        mecanumDrive.stop();
    }

    public void updateOdometry() {
        pinpoint.update();
    }

    public void setPose(double x, double y, double headingRadians) {
        pinpoint.setPosition(
                new Pose2D(
                        DistanceUnit.INCH,
                        x,
                        y,
                        AngleUnit.RADIANS,
                        headingRadians
                )
        );
    }

    public void setPose(Pose3D pose) {
        setPose(
                pose.getPosition().x / 0.0254,
                pose.getPosition().y / 0.0254,
                pose.getOrientation().getYaw(AngleUnit.RADIANS)
        );
    }

    public double getX() {
        return pinpoint.getPosition().getX(DistanceUnit.INCH);
    }

    public double getY() {
        return pinpoint.getPosition().getY(DistanceUnit.INCH);
    }

    public double getHeadingRadians() {
        return pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
    }

    public double getHeadingDegrees() {
        return pinpoint.getHeading(AngleUnit.DEGREES);
    }

    public Pose2d getPose() {
        return new Pose2d(
                getX(),
                getY(),
                new Rotation2d(getHeadingRadians())
        );
    }

    public double getVelocityX() {
        return pinpoint.getVelX(DistanceUnit.INCH);
    }

    public double getVelocityY() {
        return pinpoint.getVelY(DistanceUnit.INCH);
    }

    public double getHeadingVelocity() {
        return pinpoint.getHeadingVelocity(
                org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit.RADIANS
        );
    }

    public int getEncoderX() {
        return pinpoint.getEncoderX();
    }

    public int getEncoderY() {
        return pinpoint.getEncoderY();
    }

    public String getStatus() {
        return pinpoint.getDeviceStatus().toString();
    }

    public double getFrequency() {
        return pinpoint.getFrequency();
    }
}