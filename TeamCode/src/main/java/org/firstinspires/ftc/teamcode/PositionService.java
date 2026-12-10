package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class PositionService {
    private final GoBildaPinpointDriver ODOMETRY_HUB;
    
    // MAIN \\
    public static void main(String[] args) {}
    PositionService(GoBildaPinpointDriver ODOMETRY_HUB) {
        this.ODOMETRY_HUB = ODOMETRY_HUB;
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

    void moveTo(double speed, DcMotor frontLeftDrive, DcMotor frontRightDrive, DcMotor backLeftDrive, DcMotor backRightDrive) {
        // TODO: Make this move the robot to a specific position
    }
    
}
