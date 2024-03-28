package org.firstinspires.ftc.teamcode;


import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import org.firstinspires.ftc.robotcore.external.tfod.Recognition;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.tfod.TfodProcessor;

import java.util.HashMap;
import java.util.List;

@Disabled
public class PropDetection extends LinearOpMode {
    private final boolean USE_WEBCAM = true;  // true for webcam, false for phone camera
    private String TFOD_MODEL_ASSET;
    private String[] LABELS = {"prop"};
    private HashMap<int[], String> positions;
    private TfodProcessor tfod;
    private VisionPortal visionPortal;

    public PropDetection(String modelAsset, WebcamName webcam, String label) {
        TFOD_MODEL_ASSET = modelAsset;
        LABELS[0] = label;
        initTfod(webcam);
    }

    public PropDetection(String modelAsset, HashMap<int[], String> locations, WebcamName webcam) {
        TFOD_MODEL_ASSET = modelAsset;
        positions = locations;
        initTfod(webcam);
    }

    private void initTfod(WebcamName webcam) {

        // Create the TensorFlow processor by using a builder.
        tfod = new TfodProcessor.Builder()
                .setModelAssetName(TFOD_MODEL_ASSET)
                .setModelLabels(LABELS)
                .build();

        VisionPortal.Builder builder = new VisionPortal.Builder();

        if (USE_WEBCAM) {
            builder.setCamera(webcam);
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }

        builder.setCameraResolution(new Size(640, 480));
        builder.enableLiveView(false);

        builder.addProcessor(tfod);

        visionPortal = builder.build();

        tfod.setMinResultConfidence(0.70f);

    }   // end method initTfod()
    
    public String locationOfProp() {

        List<Recognition> currentRecognitions = tfod.getRecognitions();
        //telemetry.addData("# Objects Detected", currentRecognitions.size());

        // Step through the list of recognitions and display info for each one.
        for (Recognition recognition : currentRecognitions) {
            double x = (recognition.getLeft() + recognition.getRight()) / 2 ;
            double y = (recognition.getTop()  + recognition.getBottom()) / 2 ;

            for (int[] coordinate : positions.keySet()) {
                if ((coordinate[0] - 10 <= x && y <= coordinate[0] + 10) && (coordinate[1] - 10 <= y && y <= coordinate[1] + 10)) {
                    return positions.get(coordinate);
                }
            }
//
//            telemetry.addData(""," ");
//            telemetry.addData("Image", "%s (%.0f %% Conf.)", recognition.getLabel(), recognition.getConfidence() * 100);
//            telemetry.addData("- Position", "%.0f / %.0f", x, y);
        }   // end for() loop

        return null;
    }

    public double xLocation() {
        List<Recognition> currentRecognitions = tfod.getRecognitions();
        //telemetry.addData("# Objects Detected", currentRecognitions.size());

        double closest = 800;
        // Step through the list of recognitions and display info for each one.
        for (Recognition recognition : currentRecognitions) {
            double x = (recognition.getLeft() + recognition.getRight()) / 2;
            //if (Math.abs(320 - x) < closest) closest = x;
            closest = x;
        }

        return closest;
    }

    @Override
    public void runOpMode() throws InterruptedException {

    }
}
