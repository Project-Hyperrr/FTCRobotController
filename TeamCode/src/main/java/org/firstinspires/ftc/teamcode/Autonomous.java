/* Copyright (c) 2023 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.opencv.PredominantColorProcessor;

import java.util.List;
import java.util.Locale;

@TeleOp(name = "Autonomous", group = "Auto")
public class Autonomous extends LinearOpMode {
    private static final double BEARING_DEADZONE = 3;

    // Get the Camera
    CameraService camera = new CameraService(hardwareMap.get(WebcamName.class, "Webcam 1"), telemetry);
    // AprilTag Variables
    private String  targetName    = "none";
    private double  targetRange   = 0;
    private double  targetBearing = 0;
    private double  targetYaw     = 0;

    // OpMode \\
    @Override
    public void runOpMode() {
        // Get Motors
        DcMotor frontLeftDrive = hardwareMap.get(DcMotor.class, "FL");
        DcMotor backLeftDrive = hardwareMap.get(DcMotor.class, "BL");
        DcMotor frontRightDrive = hardwareMap.get(DcMotor.class, "FR");
        DcMotor backRightDrive = hardwareMap.get(DcMotor.class, "BR");

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        // Get Servos
        Servo cameraServo = hardwareMap.get(Servo.class, "cameraServo");
        cameraServo.scaleRange(0.0, 1.0);
        cameraServo.setPosition(0);
        cameraServo.getController().pwmEnable(); // Give power to the servo.

        // Wait until the OpMode is started.
        telemetry.addData("DS preview on/off", "3 dots, Camera Stream");
        telemetry.addData(">", "Touch START to start OpMode");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // Reset the found AprilTag
            // Detection Variables \\
            boolean targetFound = false;

            // Gamepad Controls \\
            if (gamepad1.dpad_down) { // When dpad down is pressed, turn off streaming, save resources
                camera.disablePortal();
            } else if (gamepad1.dpad_up) { // When dpad up is pressed, turn on streaming
                camera.enablePortal();
            }

            if (gamepad1.dpad_left) {
                // When dpad left is pressed, set cluster target to Blue.
                camera.setAprilTagTargetSide("B");
            } else if (gamepad1.dpad_right) {
                // When dpad right is pressed, set cluster target to Red.
                camera.setAprilTagTargetSide("R");
            }


            // AprilTag Detections \\
            AprilTagDetection detection = camera.getDetection();
            AprilTagClusterDetection clusterDetection;


            if (detection instanceof AprilTagClusterDetection) {
                clusterDetection = (AprilTagClusterDetection) detection;

                if (clusterDetection.metadata.name.startsWith(camera.getAprilTagTargetSide())) {
                    targetName    = clusterDetection.metadata.name;
                    targetRange   = clusterDetection.ftcPose.range;
                    targetBearing = clusterDetection.ftcPose.bearing;
                    targetYaw     = clusterDetection.ftcPose.yaw;
                    targetFound   = true;
                }
            }


            if (targetFound) {
                /*
                Move the Servo.

                Servo Values are 0-1, with .5 at the center.
                targetBearing is relative to where the camera is currently pointing.
                Positive is left (counterclockwise), negative is right, 0 is centered.
                */

                double currentPos = cameraServo.getPosition();
                telemetry.addData("currentPos", currentPos);

                // Only correct when the tag is meaningfully off-center, so the servo doesn't twitch on noise.
                if (Math.abs(targetBearing) > BEARING_DEADZONE) {
                    // Convert the bearing to servo units and offset from where the camera points now.
                    double targetPos = currentPos + (-targetBearing / 270.0 * .15);
                    telemetry.addData("targetPos", targetPos);

                    // Keep the position within the servo's 0-1 range.
                    cameraServo.setPosition(Range.clip(targetPos, 0.0, 1.0));
                }


                // Telemetry the AprilTag Data
                telemetry.addData("Found", "ID %d (%s)", targetName);
                telemetry.addData("Range",  "%5.1f centimeters", targetRange);
                telemetry.addData("Bearing","%3.0f degrees", targetBearing);
                telemetry.addData("Yaw","%3.0f degrees", targetYaw);
            } else { // If there isn't an AprilTag, send ColorBlob information instead.
                PredominantColorProcessor.Result result = camera.getColorBlob();
                telemetry.addData("Best Match", result.closestSwatch);
                // Formatting returns 3 integers up to 3 digits for Red, Green, and Blue.
                telemetry.addLine(String.format(Locale.ENGLISH, "RGB = (%3d, %3d, %3d)", result.RGB[0], result.RGB[1], result.RGB[2]));
            }

            telemetry.update();

            // Check only 20 times a second and give the CPU a break.
            sleep(50);
        }

        // Save resources once the OpMode has ended.
        camera.closePortal();
    }

/*
    private void MoveTo(Double posX, Double posY, Double speed) {
        // TODO: Add code to move to a location.
    }
*/
}
