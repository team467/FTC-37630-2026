package org.firstinspires.ftc.teamcode.mechanisms.drive;

import static org.firstinspires.ftc.teamcode.mechanisms.drive.DriveConstants.DRIVE_KD;
import static org.firstinspires.ftc.teamcode.mechanisms.drive.DriveConstants.DRIVE_KI;
import static org.firstinspires.ftc.teamcode.mechanisms.drive.DriveConstants.DRIVE_KP;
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

public class Drive extends SubsystemBase {

    private static final double X_OFFSET_MM = 152.4;
    private static final double Y_OFFSET_MM = 57.15;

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

        setDrivePID(DRIVE_KP, DRIVE_KI, DRIVE_KD);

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

        pinpoint.resetPosAndIMU();
    }

    public void setDrivePID(double kP, double kI, double kD) {
        frontLeftMotor.setVeloCoefficients(kP, kI, kD);
        frontRightMotor.setVeloCoefficients(kP, kI, kD);
        backLeftMotor.setVeloCoefficients(kP, kI, kD);
        backRightMotor.setVeloCoefficients(kP, kI, kD);
    }

    public void driveFieldRelative(
            double forward,
            double strafe,
            double rotate
    ) {
        pinpoint.update();
        double heading = pinpoint.getHeading(AngleUnit.DEGREES);
        mecanumDrive.driveFieldCentric(
                strafe * DRIVE_SPEED,
                forward * DRIVE_SPEED,
                rotate * TURN_SPEED,
                heading
        );
    }

    public int getDeviceID() {
        return pinpoint.getDeviceID();
    }

    public void stop() {
        mecanumDrive.stop();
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

    public double getHeadingDegrees() {
        return pinpoint.getHeading(AngleUnit.DEGREES);
    }

    public double getHeadingRadians() {
        return pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
    }
    
    public Pose2d getPose() {
        return new Pose2d(
                pinpoint.getPosition().getX(DistanceUnit.INCH),
                pinpoint.getPosition().getY(DistanceUnit.INCH),
                new Rotation2d(getHeadingRadians())
        );
    }

    public String getStatus() {
        return pinpoint.getDeviceStatus().toString();
    }

    @Override
    public void periodic() {
        pinpoint.update();
    }
}
