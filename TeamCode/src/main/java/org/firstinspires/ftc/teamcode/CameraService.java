package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import android.util.Size;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.firstinspires.ftc.vision.opencv.PredominantColorProcessor;

import java.util.List;
import java.util.Locale;

public class CameraService {
    // AprilTag Variables
    AprilTagProcessor aprilTag;
    private String aprilTagTargetSide = "R"; // Whether to target BLUE or RED AprilTags
    // ColorBlob Variables
    private PredominantColorProcessor colorSensor;
    // VisionPortal Variables
    private VisionPortal visionPortal;
    private final Telemetry TELEMETRY;

    // Get the odometry hub from hardware
    GoBildaPinpointDriver OdometryHub = hardwareMap.get(GoBildaPinpointDriver.class, "Odometry");

    public static void main(String[] args) {}

    // CONSTRUCTOR \\
    public CameraService(WebcamName webcam, Telemetry TELEMETRY) {
        this.TELEMETRY = TELEMETRY;
        initCamera(webcam); // Initialize the vision portal as well as the color blob and april tag sensors.
    }
    
    // FUNCTIONS \\
    void initCamera(WebcamName webcam) {

        aprilTag = new AprilTagProcessor.Builder()

                .setDrawAxes(true)
                .setDrawTagOutline(true)
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getSampleTagLibrary())
                .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                .setDrawCubeProjection(false)

                .build();
        // end

        colorSensor = new PredominantColorProcessor.Builder()
                // The Region of Interest to check the color of.
                .setRoi(ImageRegion.asUnityCenterCoordinates(-0.1, 0.1, 0.1, -0.1))
                // All the preset colors to look for.
                .setSwatches(
                        PredominantColorProcessor.Swatch.ARTIFACT_GREEN,
                        PredominantColorProcessor.Swatch.ARTIFACT_PURPLE,
                        PredominantColorProcessor.Swatch.RED,
                        PredominantColorProcessor.Swatch.BLUE,
                        PredominantColorProcessor.Swatch.YELLOW,
                        PredominantColorProcessor.Swatch.BLACK,
                        PredominantColorProcessor.Swatch.WHITE)
                .build();
        // end

        VisionPortal.Builder builder = new VisionPortal.Builder();

        builder.setCamera(webcam);
        builder.setCameraResolution(new Size(1280, 720));
        builder.enableLiveView(true); // Enable live preview of camera
        builder.setStreamFormat(VisionPortal.StreamFormat.YUY2);
        builder.setAutoStopLiveView(false);

        // Set and enable the processors.
        builder.addProcessor(aprilTag);
        builder.addProcessor(colorSensor);

        // Build the Vision Portal, using the above settings.
        visionPortal = builder.build();
        // end
    }


    // VisionPortal Functions
    void disablePortal() { visionPortal.stopStreaming(); }
    void enablePortal()  { visionPortal.resumeStreaming(); }
    void closePortal()   { visionPortal.close(); }

    // ColorBlob Functions
    PredominantColorProcessor.Result getColorBlob() {
        return colorSensor.getAnalysis();
    }

    // AprilTag Functions
    void setAprilTagTargetSide(String sideLetter) { aprilTagTargetSide = sideLetter;}
    String getAprilTagTargetSide() { return aprilTagTargetSide; }
    public AprilTagDetection getDetection() {
        AprilTagDetection result = null;

        List<AprilTagDetection> currentDetections = aprilTag.getDetections(); // Get all detected april tags
        // For each detection in the detected april tags...
        for (AprilTagDetection detection : currentDetections) {
            // If the detection is a Single AprilTag...
            if (detection instanceof AprilTagSingleDetection) {

                /*
                // Change the detection type from an `AprilTagDetection` to a `AprilTagSingleDetection`
                AprilTagSingleDetection singleDetection = (AprilTagSingleDetection) detection;

                // Check if there is information on this tag in SDK Library
                if (singleDetection.metadata == null) {
                    TELEMETRY.addData("Unknown Tag", "Tag is not in SDK Library");
                    return null;
                }

                // Check if the tag is the target
                if (getAprilTagTarget() < 0 || singleDetection.id == getAprilTagTarget()) {
                    // Return the result to the parent class.
                    result = singleDetection;
                } else {
                    // This tag is in the library but is not a target.
                    TELEMETRY.addData("Skipping Tag", "Tag ID " + singleDetection.id + " is not desired");
                }*/
                TELEMETRY.addData("Wrong Tag", "This is a single tag, and isn't used in the BioBuzz competition!");

            } else if (detection instanceof AprilTagClusterDetection) {

                // Convert to cluster and return.
                result = (AprilTagClusterDetection) detection;

            }
        }
        return result;
    }
}
