
package org.firstinspires.ftc.teamcode.mechanisms.drive;

import static org.firstinspires.ftc.teamcode.mechanisms.drive.DriveConstants.DRIVE_SPEED;
import static org.firstinspires.ftc.teamcode.mechanisms.drive.DriveConstants.TURN_SPEED;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.drivebase.MecanumDrive;
import com.seattlesolvers.solverslib.geometry.Pose2d;
import com.seattlesolvers.solverslib.geometry.Rotation2d;
import com.seattlesolvers.solverslib.geometry.Translation2d;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.kinematics.wpilibkinematics.MecanumDriveKinematics;
import com.seattlesolvers.solverslib.kinematics.wpilibkinematics.MecanumDriveOdometry;
import com.seattlesolvers.solverslib.kinematics.wpilibkinematics.MecanumDriveWheelSpeeds;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

public class Drive extends SubsystemBase {

    private static final double WHEEL_RADIUS_IN = 2.04724;
    private static final double TICKS_PER_REV = 28;
    private static final double GEAR_RATIO = 19.2;
    private static final double WHEEL_OFFSET_X_IN = 4.961;
    private static final double WHEEL_OFFSET_Y_IN = 9.670705;
    private static final boolean RIGHT_MOTORS_IDENTICAL_WIRING = true;

    private static final double METERS_PER_TICK =
            (2.0 * Math.PI * WHEEL_RADIUS_IN * 0.0254)
                    / (TICKS_PER_REV * GEAR_RATIO);

    private static final double RIGHT_ENCODER_SIGN =
            RIGHT_MOTORS_IDENTICAL_WIRING ? -1.0 : 1.0;

    private MecanumDrive mecanumDrive = null;
    private IMU imu  = null;
    private MecanumDriveKinematics kinematics = null;
    private MecanumDriveOdometry odometry = null;

    private Motor frontLeftMotor = null;
    private Motor frontRightMotor = null;
    private Motor backLeftMotor = null;
    private Motor backRightMotor = null;

    private double lastTimestamp = 0;
    private double lastFrontLeftTicks = 0;
    private double lastFrontRightTicks = 0;
    private double lastBackLeftTicks = 0;
    private double lastBackRightTicks = 0;

    private GoBildaPinpointDriver pinpoint = null;

    public Drive() {}

    public void init(HardwareMap hwMap) {
        frontLeftMotor = new Motor(hwMap, "frontLeftMotor");
        frontRightMotor = new Motor(hwMap, "frontRightMotor");
        backLeftMotor = new Motor(hwMap, "backLeftMotor");
        backRightMotor = new Motor(hwMap, "backRightMotor");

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

        //mecanumDrive.setRightSideInverted(!RIGHT_MOTORS_IDENTICAL_WIRING);

        imu = hwMap.get(IMU.class, "imu");

        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        ));

        // Set the current robot direction as field heading zero.
        imu.resetYaw();

        double x = WHEEL_OFFSET_X_IN * 0.0254;
        double y = WHEEL_OFFSET_Y_IN * 0.0254;

        kinematics = new MecanumDriveKinematics(
                new Translation2d(x, y),
                new Translation2d(x, -y),
                new Translation2d(-x, y),
                new Translation2d(-x, -y)
        );

        pinpoint = hwMap.get(GoBildaPinpointDriver.class, "pinpoint");
        setPose(0, 0, 0);

        odometry = new MecanumDriveOdometry(
                kinematics,
                getHeadingRotation()
        );

        resetEncoderTracking();
    }

    @Override
    public void periodic() {
        updateOdometry();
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
                getHeadingRadians()
        );
    }

    public void stop() {
        mecanumDrive.stop();
    }

    public void updateOdometry() {
        double now = System.nanoTime() / 1_000_000_000.0;
        double dt = now - lastTimestamp;

        double frontLeftTicks = frontLeftMotor.getCurrentPosition();
        double frontRightTicks = frontRightMotor.getCurrentPosition();
        double backLeftTicks = backLeftMotor.getCurrentPosition();
        double backRightTicks = backRightMotor.getCurrentPosition();

        double frontLeftDelta = frontLeftTicks - lastFrontLeftTicks;
        double frontRightDelta = frontRightTicks - lastFrontRightTicks;
        double backLeftDelta = backLeftTicks - lastBackLeftTicks;
        double backRightDelta = backRightTicks - lastBackRightTicks;

        lastFrontLeftTicks = frontLeftTicks;
        lastFrontRightTicks = frontRightTicks;
        lastBackLeftTicks = backLeftTicks;
        lastBackRightTicks = backRightTicks;
        lastTimestamp = now;

        update();

        MecanumDriveWheelSpeeds wheelSpeeds =
                new MecanumDriveWheelSpeeds(
                        frontLeftDelta * METERS_PER_TICK / dt,
                        frontRightDelta * METERS_PER_TICK
                                * RIGHT_ENCODER_SIGN / dt,
                        backLeftDelta * METERS_PER_TICK / dt,
                        backRightDelta * METERS_PER_TICK
                                * RIGHT_ENCODER_SIGN / dt
                );

        odometry.updateWithTime(
                now,
                getHeadingRotation(),
                wheelSpeeds
        );
    }

    public Pose2d getPoseMeters() {
        return odometry.getPoseMeters();
    }

    public void setPose(Pose3D pose) {
        Position position = pose.getPosition();
        setPose(position.x, position.y, pose.getOrientation().getYaw(AngleUnit.DEGREES));
    }

    public void resetEncoderTracking() {
        frontLeftMotor.resetEncoder();
        frontRightMotor.resetEncoder();
        backLeftMotor.resetEncoder();
        backRightMotor.resetEncoder();

        lastFrontLeftTicks = 0.0;
        lastFrontRightTicks = 0.0;
        lastBackLeftTicks = 0.0;
        lastBackRightTicks = 0.0;
        lastTimestamp = System.nanoTime() / 1_000_000_000.0;
    }

    public double getHeadingDegrees() {
        return pinpoint.getHeading(AngleUnit.DEGREES);
    }

    public double getHeadingRadians() {
        return Math.toRadians(getHeadingDegrees());
    }

    private Rotation2d getHeadingRotation() {
        return Rotation2d.fromDegrees(getHeadingDegrees());
    }


public void driveFieldRelative(
        double forward,
        double strafe,
        double rotate,
        double headingRadians
) {
        forward = -forward;
        strafe = -strafe;

        mecanumDrive.driveFieldCentric(
                -strafe * DRIVE_SPEED,
                forward * DRIVE_SPEED,
                -rotate * TURN_SPEED,
                headingRadians
        );
    }

    // Pod configuration
    private static final double X_OFFSET_MM = 0.0;
    private static final double Y_OFFSET_MM = 0.0;

    // Change this if using swingarm pods.
    private static final GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;

    public Drive(HardwareMap hardwareMap) {

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint"
        );

        configure();
    }

    private void configure() {

        // Configure pod mounting positions
        pinpoint.setOffsets(
                X_OFFSET_MM,
                Y_OFFSET_MM,
                DistanceUnit.MM
        );

        // Configure pod encoder resolution
        pinpoint.setEncoderResolution(POD_TYPE);

        // Configure encoder directions
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
    }

    public void update() {
        pinpoint.update();
    }

    public void reset() {
        pinpoint.resetPosAndIMU();
    }

    public void setPose(double x, double y, double heading) {
        pinpoint.setPosition(
                new Pose2D(
                        DistanceUnit.INCH,
                        x,
                        y,
                        AngleUnit.RADIANS,
                        heading
                )
        );
    }

    public double getX() {
        return pinpoint.getPosition().getX(DistanceUnit.INCH);
    }

    public double getY() {
        return pinpoint.getPosition().getY(DistanceUnit.INCH);
    }

    public double getHeading() {
        return pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
    }

    public Pose2d getPose() {

        return new Pose2d(
                getX(),
                getY(),
                new Rotation2d(getHeading())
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
                UnnormalizedAngleUnit.RADIANS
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
