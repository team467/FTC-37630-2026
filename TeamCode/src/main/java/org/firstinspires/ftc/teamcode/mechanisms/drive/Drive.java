package org.firstinspires.ftc.teamcode.mechanisms.drive;

import static org.firstinspires.ftc.teamcode.mechanisms.drive.DriveConstants.DRIVE_SPEED;
import static org.firstinspires.ftc.teamcode.mechanisms.drive.DriveConstants.TURN_SPEED;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.drivebase.MecanumDrive;
import com.seattlesolvers.solverslib.geometry.Pose2d;
import com.seattlesolvers.solverslib.geometry.Rotation2d;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.function.DoubleSupplier;

public class Drive extends SubsystemBase {
    private MecanumDrive mecanumDrive;
    private GoBildaPinpointDriver pinpoint;

    private Motor frontLeftMotor;
    private Motor frontRightMotor;
    private Motor backLeftMotor;
    private Motor backRightMotor;
    private Telemetry telemetry;

    public void init(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        frontLeftMotor = new Motor(hardwareMap, "frontLeftMotor");
        frontRightMotor = new Motor(hardwareMap, "frontRightMotor");
        backLeftMotor = new Motor(hardwareMap, "backLeftMotor");
        backRightMotor = new Motor(hardwareMap, "backRightMotor");

        frontLeftMotor.setRunMode(Motor.RunMode.VelocityControl);
        frontRightMotor.setRunMode(Motor.RunMode.VelocityControl);
        backLeftMotor.setRunMode(Motor.RunMode.VelocityControl);
        backRightMotor.setRunMode(Motor.RunMode.VelocityControl);

        setDrivePID(DriveConstants.DRIVE_KP, DriveConstants.DRIVE_KI, DriveConstants.DRIVE_KD);

        frontLeftMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);

        mecanumDrive = new MecanumDrive(
                frontLeftMotor,
                frontRightMotor,
                backLeftMotor,
                backRightMotor);

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint");

        pinpoint.setOffsets(DriveConstants.X_OFFSET, DriveConstants.Y_OFFSET, DistanceUnit.MM);
        pinpoint.setEncoderResolution(DriveConstants.POD_TYPE);

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);

        pinpoint.resetPosAndIMU();
    }

    private void setDrivePID(double kP, double kI, double kD) {
        frontLeftMotor.setVeloCoefficients(kP, kI, kD);
        frontRightMotor.setVeloCoefficients(kP, kI, kD);
        backLeftMotor.setVeloCoefficients(kP, kI, kD);
        backRightMotor.setVeloCoefficients(kP, kI, kD);
    }

    public Command driveFieldRelative(
            DoubleSupplier forward,
            DoubleSupplier strafe,
            DoubleSupplier rotate) {
        return runEnd(
                () -> {
                    pinpoint.update();
                    mecanumDrive.driveFieldCentric(
                            strafe.getAsDouble() * DRIVE_SPEED,
                            forward.getAsDouble() * DRIVE_SPEED,
                            rotate.getAsDouble() * TURN_SPEED,
                            getHeadingDegrees());
                },
                () -> mecanumDrive.stop());
    }

    public int getDeviceID() {
        return pinpoint.getDeviceID();
    }

    public void setPose(double x, double y, double headingRadians) {
        pinpoint.setPosition(
                new Pose2D(
                        DistanceUnit.INCH,
                        x,
                        y,
                        AngleUnit.RADIANS,
                        headingRadians));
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
                new Rotation2d(getHeadingRadians()));
    }

    public String getStatus() {
        return pinpoint.getDeviceStatus().toString();
    }

    @Override
    public void periodic() {
        pinpoint.update();

        telemetry.addData("Device ID", getDeviceID());
        telemetry.addData("Heading (Degrees)", getHeadingDegrees());
        telemetry.addData("Pose", getPose());
        telemetry.addData("Pinpoint Status", getStatus());
        telemetry.update();
    }

}
