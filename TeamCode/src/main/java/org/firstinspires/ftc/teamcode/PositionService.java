package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class PositionService {
    private GoBildaPinpointDriver odometry;
    
    // MAIN \\
    public static void main(String[] args) {}
    PositionService(GoBildaPinpointDriver odometry) {
        this.odometry = odometry;
        initOdometry(); // Initialize the OdometryHub.
    }

    void initOdometry() {
        // Distance of Odometry Pods from actual center position
        odometry.setOffsets(0, -0, DistanceUnit.MM);

        // We use SwingArm pods.
        odometry.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);

        // Set the direction of the X and Y pod.
        // X increase when moving forward. Y (strafe) pod should increase when moving left.

        odometry.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);

        // Recalibration position and IMU to start at (0,0)
        odometry.resetPosAndIMU();

        odometry.setPosition(new Pose2D(DistanceUnit.CM, 0, 0, AngleUnit.DEGREES, 0));
    }
    
}
