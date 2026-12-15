/* Copyright (c) 2021 FIRST. All rights reserved.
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

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name="OmniOpMode", group="OpMode")
public class OmniOpMode extends LinearOpMode {

    private final ElapsedTime RUNTIME = new ElapsedTime();

    // Prepare motors
    private DcMotor frontLeftDrive;
    private DcMotor backLeftDrive;
    private DcMotor frontRightDrive;
    private DcMotor backRightDrive;

    // Prepare servos
    private CRServo shooter;
    private CRServo intake;
    private Servo turret;

    // Prepare Services
    private PositionService odometry;
    private CameraService camera;

    // Miscellaneous variables
    private double Speed = 1.0;
    String intakeResult = "Powered Off";
    String shooterResult = "Powered Off";

    @Override
    public void runOpMode() {
        // Get the motors from Configuration
        frontLeftDrive = hardwareMap.get(DcMotor.class, "FL");
        backLeftDrive = hardwareMap.get(DcMotor.class, "BL");
        frontRightDrive = hardwareMap.get(DcMotor.class, "FR");
        backRightDrive = hardwareMap.get(DcMotor.class, "BR");

        // Get Servos from Configuration
        intake = hardwareMap.get(CRServo.class, "intake" );
        shooter = hardwareMap.get(CRServo.class, "shooter");
        turret = hardwareMap.get(Servo.class, "turret");

        // Get Position and Camera Service classes.
        odometry = new PositionService(hardwareMap.get(GoBildaPinpointDriver.class, "Odometry"), frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive);
        CameraService camera = new CameraService(hardwareMap.get(WebcamName.class, "Webcam 1"), telemetry);

        // Set the direction of the motors
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        // Wait for the driver to press START
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        RUNTIME.reset();

        while (opModeIsActive()) {
            double max;

            Pose2D currentPosition = odometry.getPosition();

            //  MOVEMENT LOGIC  \\

            // Check for speed changes
            if (gamepad1.dpad_up) {
                Speed = Speed + 0.1;
            } else if (gamepad1.dpad_down) {
                Speed = Speed - 0.1;

                if (Speed < 0) {
                    Speed = 0;
                }
            }

            // Axial:    Forward/Backward
            // Lateral:  Right/Left
            // Yaw:      Rotation

            // Convert the joystick axis into variables
            double axial   = -gamepad1.left_stick_y;  // Stick gives inverted value
            double lateral =  gamepad1.left_stick_x;
            double yaw     =  gamepad1.right_stick_x;

            // Combine the joystick requests each wheel's power.
            double frontLeftPower  = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower   = axial - lateral + yaw;
            double backRightPower  = axial + lateral - yaw;

            // Make sure no wheel is over 1.0
            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower  /= max;
                frontRightPower /= max;
                backLeftPower   /= max;
                backRightPower  /= max;
            }

            // Factor in speed
            frontLeftPower = frontLeftPower * Speed;
            frontRightPower = frontRightPower * Speed;
            backLeftPower = backLeftPower * Speed;
            backRightPower = backRightPower * Speed;

            // Send calculated power to wheels
            frontLeftDrive.setPower(frontLeftPower);
            frontRightDrive.setPower(frontRightPower);
            backLeftDrive.setPower(backLeftPower);
            backRightDrive.setPower(backRightPower);

            //  SHOOTING LOGIC  \\

            // Intake control
            if (gamepad1.x) {
                intake.setPower(1);
                intakeResult = "Powered On";
            } else if (gamepad1.a) {
                intake.setPower(0);
                intakeResult = "Powered Off";
            }
            telemetry.addData("Intake", intakeResult);

            // Shooter control
            if (gamepad1.y) {
                shooter.setPower(1);
                shooterResult = "Powered On";
            } else if (gamepad1.b) {
                shooter.setPower(0);
                shooterResult = "Powered Off";
            }
            telemetry.addData("Shooter", shooterResult);


            //  TELEMETRY  \\

            // Show the elapsed game time and wheel power.
            telemetry.addData("Status", "Run Time: " + RUNTIME.toString());
            telemetry.addData("Speed Multiplier", Speed);
            telemetry.addData("Front left/Right", "%4.2f, %4.2f", frontLeftPower, frontRightPower);
            telemetry.addData("Back  left/Right", "%4.2f, %4.2f", backLeftPower, backRightPower);
            // Show odometry data
            telemetry.addData("X coordinate (CM)", currentPosition.getX(DistanceUnit.CM));
            telemetry.addData("Y coordinate (CM)", currentPosition.getY(DistanceUnit.CM));
            telemetry.addData("Heading angle (DEGREES)", currentPosition.getHeading(AngleUnit.DEGREES));
            // Send the telemetry to the driver station
            telemetry.update();
        }
    }
}
