package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class PositionService {
    private final GoBildaPinpointDriver ODOMETRY_HUB;

    // Motor Variables
    DcMotor frontLeftDrive;
    DcMotor frontRightDrive;
    DcMotor backLeftDrive;
    DcMotor backRightDrive;

    // MAIN \\
    public static void main(String[] args) {}
    PositionService(GoBildaPinpointDriver ODOMETRY_HUB, DcMotor frontLeftDrive, DcMotor frontRightDrive, DcMotor backLeftDrive, DcMotor backRightDrive) {
        this.ODOMETRY_HUB = ODOMETRY_HUB;

        this.frontLeftDrive = frontLeftDrive;
        this.frontRightDrive = frontRightDrive;
        this.backLeftDrive = backLeftDrive;
        this.backRightDrive = backRightDrive;

        initOdometry(); // Initialize the OdometryHub.
    }

    void initOdometry() {
        // Distance of Odometry Pods from actual center position
        ODOMETRY_HUB.setOffsets(0, -0, DistanceUnit.MM);

        // We use SwingArm pods.
        ODOMETRY_HUB.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);

        // Set the direction of the X and Y pod.
        // X increase when moving forward. Y (strafe) pod should increase when moving left.

        ODOMETRY_HUB.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);

        // Recalibration position and IMU to start at (0,0)
        ODOMETRY_HUB.resetPosAndIMU();

        ODOMETRY_HUB.setPosition(new Pose2D(DistanceUnit.CM, 0, 0, AngleUnit.DEGREES, 0));
    }

    Pose2D getPosition() {
        ODOMETRY_HUB.update();
        return ODOMETRY_HUB.getPosition();
    }

    void StopMovement() {
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
    }


    /*
    void moveTo() {
        // TODO: Make this move the robot to a specific position


        // Calculate wheel powers.
        double frontLeftPower    =  x - y - yaw;
        double frontRightPower   =  x + y + yaw;
        double backLeftPower     =  x + y - yaw;
        double backRightPower    =  x - y + yaw;


        // Ensure wheel powers are less than 1.0
        double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        // Send powers to the wheels.
        frontLeftDrive.setPower(frontLeftPower);
        frontRightDrive.setPower(frontRightPower);
        backLeftDrive.setPower(backLeftPower);
        backRightDrive.setPower(backRightPower);
    }
    */
}
