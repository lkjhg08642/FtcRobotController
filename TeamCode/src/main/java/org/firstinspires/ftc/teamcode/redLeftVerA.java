package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.acmerobotics.roadrunner.trajectory.Trajectory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.auto.AprilTagDetectionPipeline;
import org.firstinspires.ftc.teamcode.drive.PenguinRobotConfig;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;
import org.openftc.apriltag.AprilTagDetection;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvWebcam;

import java.util.ArrayList;

@Autonomous(name="Left Red New")
public class redLeftVerA extends LinearOpMode {

    //April Tag Variables
    final double FEET_PER_METER = 3.28084;
    // Lens intrinsics
    // UNITS ARE PIXELS
    // NOTE: this calibration is for the C920 webcam at 800x448.
    // You will need to do your own calibration for other configurations!
    double fx = 578.272;
    double fy = 578.272;
    double cx = 402.145;
    double cy = 221.506;
    // UNITS ARE METERS
    double tagsize = 0.166;
    //int ID_TAG_OF_INTEREST = 18; // Tag ID 18 from the 36h11 family
    int Left = 1;
    int Middle = 2;
    int Right = 3;

    public void runOpMode() {
        PenguinRobotConfig drive = new PenguinRobotConfig(hardwareMap);

        //Servo Setup
        CRServo leftIntake = hardwareMap.crservo.get("leftIntake");
        CRServo rightIntake = hardwareMap.crservo.get("rightIntake");
        Servo leftArm = hardwareMap.servo.get("leftOrm");
        Servo rightArm = hardwareMap.servo.get("rightOrm");
        Servo gripper = hardwareMap.servo.get("gripper");
        Servo sliderLeft = hardwareMap.servo.get("sliderLeft");
        Servo sliderRight = hardwareMap.servo.get("sliderRight");
        rightArm.setDirection(Servo.Direction.REVERSE);

        //Declaring Variables
        double sliderPosUp = 0.475;
        double sliderMedPosUp = 0.3;
        double sliderPosDn = 0.05;

        double armPosUp = 0.5+0.005;
        double armPosMedUp = 0.6425+0.005;
        double armLowPosUp = 0.76+0.005;
        double armPosDn = 0.056+0.005;
        double armCyclePosUp = 0.801;
        double armCyclePosDn = 0.84+0.005;
        double gripClamped = 0.32;
        OpenCvWebcam webcam;

        //Pipline Setup
        OpenCvCamera camera;
        AprilTagDetectionPipeline aprilTagDetectionPipeline;

        AprilTagDetection tagOfInterest = null;
        int cameraMonitorViewId = hardwareMap.appContext.getResources().getIdentifier("cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
        camera = OpenCvCameraFactory.getInstance().createWebcam(hardwareMap.get(WebcamName.class, "webcam"), cameraMonitorViewId);
        aprilTagDetectionPipeline = new AprilTagDetectionPipeline(tagsize, fx, fy, cx, cy);

        camera.setPipeline(aprilTagDetectionPipeline);
        camera.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener()
        {
            @Override
            public void onOpened()
            {
                camera.startStreaming(800,448, OpenCvCameraRotation.UPSIDE_DOWN);
            }

            @Override
            public void onError(int errorCode)
            {

            }
        });
            telemetry.setMsTransmissionInterval(50);

        //Init Servo Positions
        sliderLeft.setPosition(1);
        sliderRight.setPosition(0);
        leftArm.setPosition(armPosDn);
        rightArm.setPosition(armPosDn);
        gripper.setPosition(0);

        //Starting Position
        Pose2d startPose = new Pose2d(64.5, -31.75, Math.toRadians(90));
        drive.setPoseEstimate(startPose);
        //setting up trajectory to deposit preload

        TrajectorySequence preload = drive.trajectorySequenceBuilder(startPose)
                .UNSTABLE_addDisplacementMarkerOffset(1, () ->{
                    gripper.setPosition(gripClamped);
                })
                .lineToLinearHeading(new Pose2d(62, -35, Math.toRadians(270)))
                .UNSTABLE_addDisplacementMarkerOffset(1, () -> {
                    sliderLeft.setPosition(1 - sliderPosUp);
                    sliderRight.setPosition(sliderPosUp);
                })
                .UNSTABLE_addDisplacementMarkerOffset(25, () -> {
                    leftArm.setPosition(0.575);
                    rightArm.setPosition(0.575);
                })
                .UNSTABLE_addDisplacementMarkerOffset(35,() -> {
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })

                .lineToConstantHeading(new Vector2d(12,-33))
                .turn(Math.toRadians(-40))
                .waitSeconds(0.075)
                .addTemporalMarker(() -> {
                    gripper.setPosition(0);
                })
                .waitSeconds(0.1)
                .build();


        //Setting up trajectory for cycle 1
        TrajectorySequence cycleOne = drive.trajectorySequenceBuilder(preload.end())
                .UNSTABLE_addTemporalMarkerOffset(1,()-> {
                    gripper.setPosition(0.15);
                    leftArm.setPosition(armCyclePosUp);
                    rightArm.setPosition(armCyclePosUp);
                })
                .UNSTABLE_addDisplacementMarkerOffset(5,()->{
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                //-9.25
                .lineToLinearHeading(new Pose2d(10.5,-48, Math.toRadians(90)))

                .back(3)
                .addTemporalMarker(()-> {
                    leftArm.setPosition(armCyclePosDn);
                    rightArm.setPosition(armCyclePosDn);
                })
                .waitSeconds(0.1)
                .addTemporalMarker( () -> {
                    gripper.setPosition(gripClamped);
                })
                .waitSeconds(0.15)

                .addTemporalMarker(() -> {
                    sliderLeft.setPosition(1-sliderPosUp);
                    sliderRight.setPosition(sliderPosUp);
                })
                .forward(2.25)
                .addTemporalMarker(() -> {
                    leftArm.setPosition(0.575);
                    rightArm.setPosition((0.575));
                })

                .UNSTABLE_addTemporalMarkerOffset(0.5,()-> {
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                .lineToLinearHeading(new Pose2d(13,-34,Math.toRadians(230)))
                .waitSeconds(0.075)
                .addTemporalMarker(() -> {
                    gripper.setPosition(0);
                })
                .waitSeconds(0.1)
                .build();

        //Setting up for second cycle
        TrajectorySequence cycleTwo = drive.trajectorySequenceBuilder(cycleOne.end())
                .UNSTABLE_addDisplacementMarkerOffset(2,()-> {
                    gripper.setPosition(0.15);
                    leftArm.setPosition(0.82);
                    rightArm.setPosition(0.82);
                })
                .UNSTABLE_addDisplacementMarkerOffset(5,()->{
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                .lineToLinearHeading(new Pose2d(10.5,-48, Math.toRadians(90)))
                .back(3)
                .waitSeconds(0.1)
                .addTemporalMarker(() -> {
                    leftArm.setPosition(0.87);
                    rightArm.setPosition(0.87);
                })
                .waitSeconds(0.1)
                .addTemporalMarker(() -> {
                    gripper.setPosition(gripClamped);
                })
                .waitSeconds(0.15)
                .addTemporalMarker(() -> {
                    sliderLeft.setPosition(1-sliderPosUp);
                    sliderRight.setPosition(sliderPosUp);
                })
                .forward(2.25)
                .addTemporalMarker(() -> {
                    leftArm.setPosition(0.575);
                    rightArm.setPosition((0.575));
                })

                .UNSTABLE_addTemporalMarkerOffset(0.5,()-> {
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                //.lineToLinearHeading(new Pose2d(12,-37,Math.toRadians(230)))
                .lineToLinearHeading(new Pose2d(13,-34,Math.toRadians(230)))
                .waitSeconds(0.075)
                .addTemporalMarker(() -> {
                    gripper.setPosition(0);
                })
                .waitSeconds(0.1)
                .build();


        //Setting up trajectory for cycle 3
        TrajectorySequence cycleThree = drive.trajectorySequenceBuilder(cycleTwo.end())
//                .UNSTABLE_addDisplacementMarkerOffset(4,() -> {
//                    sliderLeft.setPosition(1 - sliderPosDn);
//                    sliderRight.setPosition(sliderPosDn);
//                    leftArm.setPosition(0.8275);
//                    rightArm.setPosition(0.8275);
//                    gripper.setPosition(0.15);
//                })
                .UNSTABLE_addDisplacementMarkerOffset(2,()-> {
                    gripper.setPosition(0.15);
                    leftArm.setPosition(0.8275);
                    rightArm.setPosition(0.8275);
                })
                .UNSTABLE_addDisplacementMarkerOffset(5,()->{
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                .lineToLinearHeading(new Pose2d(10,-48, Math.toRadians(90)))

                .back(3)
                .addTemporalMarker(()-> {
                    leftArm.setPosition(0.885);
                    rightArm.setPosition(0.885);
                })

                .waitSeconds(0.1)
                .addTemporalMarker(() -> {
                    gripper.setPosition(gripClamped);
                })
                .waitSeconds(0.15)
                .addTemporalMarker(() -> {
                    sliderLeft.setPosition(1-sliderPosUp);
                    sliderRight.setPosition(sliderPosUp);
                })
                .forward(3.25)
                .addTemporalMarker(() -> {
                    leftArm.setPosition(0.575);
                    rightArm.setPosition((0.575));
                })

                .UNSTABLE_addTemporalMarkerOffset(0.5,()-> {
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                //.lineToLinearHeading(new Pose2d(12,-37,Math.toRadians(230)))
                .lineToLinearHeading(new Pose2d(13,-34,Math.toRadians(230)))
                .waitSeconds(0.075)
                .addTemporalMarker(() -> {
                    gripper.setPosition(0);
                })
                .waitSeconds(0.1)
                .build();

        TrajectorySequence cycleFour = drive.trajectorySequenceBuilder(cycleThree.end())
//                .UNSTABLE_addDisplacementMarkerOffset(4,() -> {
//                    sliderLeft.setPosition(1 - sliderPosDn);
//                    sliderRight.setPosition(sliderPosDn);
//                    leftArm.setPosition(0.86);
//                    rightArm.setPosition(0.86);
//                    gripper.setPosition(0.15);
//                })
                .UNSTABLE_addDisplacementMarkerOffset(2,()-> {
                    gripper.setPosition(0.15);
                    leftArm.setPosition(0.86);
                    rightArm.setPosition(0.86);
                })
                .UNSTABLE_addDisplacementMarkerOffset(5,()->{
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                //-10, -50.5
                .lineToLinearHeading(new Pose2d(10,-50.5,Math.toRadians(90)))
                //decrease in terms of negative maybe ^

                .back(3)
                .waitSeconds(0.1)
                .addTemporalMarker(()-> {
                    leftArm.setPosition(0.9);
                    rightArm.setPosition(0.9);
                })
                .waitSeconds(0.1)
                .addTemporalMarker(() -> {
                    gripper.setPosition(gripClamped);
                })
                .waitSeconds(0.15)
                .addTemporalMarker(() -> {
                    sliderLeft.setPosition(1-sliderPosUp);
                    sliderRight.setPosition(sliderPosUp);
                })
                .forward(2.25)
                .addTemporalMarker(() -> {
                    leftArm.setPosition(armLowPosUp);
                    rightArm.setPosition(armLowPosUp);
                })

                .UNSTABLE_addDisplacementMarkerOffset(3,() -> {
                    sliderLeft.setPosition(1-sliderMedPosUp);
                    sliderRight.setPosition(sliderMedPosUp);
                })
                .splineTo(new Vector2d (10.5,-35.5), Math.toRadians(130))
                .waitSeconds(0.1)
                .addTemporalMarker(() -> {
                    gripper.setPosition(0);
                })
                .waitSeconds(0.1)
                .build();

        TrajectorySequence parkOne = drive.trajectorySequenceBuilder(cycleThree.end())
                .addTemporalMarker(() -> {
                    leftArm.setPosition(armPosDn);
                    rightArm.setPosition(armPosDn);
                })
                .back(5.5)

                .UNSTABLE_addDisplacementMarkerOffset(3,() -> {
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                .lineToLinearHeading(new Pose2d(-10,-14,Math.toRadians(0)))
                .build();

        Trajectory parkTwo1 = drive.trajectoryBuilder(cycleFour.end())
                .back(3)
                .addDisplacementMarker(2,() -> {
                    leftArm.setPosition(armPosDn);
                    rightArm.setPosition(armPosDn);
                })
                .build();
        Trajectory parkTwo2 = drive.trajectoryBuilder(parkTwo1.end())
                .addDisplacementMarker(3, () -> {
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                .splineToLinearHeading(new Pose2d(-12,-40),Math.toRadians(90))
                .build();

        Trajectory parkThree1 = drive.trajectoryBuilder(cycleFour.end())
                .back(3)
                .addDisplacementMarker(2,() -> {
                    leftArm.setPosition(armPosDn);
                    rightArm.setPosition(armPosDn);
                })
                .build();

        Trajectory parkThree2 = drive.trajectoryBuilder(parkThree1.end())
                .addDisplacementMarker(3,() -> {
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                .lineToLinearHeading(new Pose2d(-12,-65,Math.toRadians(90)))
                .build();

        while (!isStarted() && !isStopRequested()) {
            ArrayList<AprilTagDetection> currentDetections = aprilTagDetectionPipeline.getLatestDetections();

            if(currentDetections.size() != 0) {
                boolean tagFound = false;

                for(AprilTagDetection tag : currentDetections) {
                    if(tag.id == Left || tag.id == Middle || tag.id == Right) {
                        tagOfInterest = tag;
                        tagFound = true;
                        break;
                    }
                }

                if(tagFound) {
                    telemetry.addLine("Tag of interest is in sight!\n\nLocation data:");
                    tagToTelemetry(tagOfInterest);
                }
                else {
                    telemetry.addLine("Don't see tag of interest :(");

                    if(tagOfInterest == null) {
                        telemetry.addLine("(The tag has never been seen)");
                    }
                    else {
                        telemetry.addLine("\nBut we HAVE seen the tag before; last seen at:");
                        tagToTelemetry(tagOfInterest);
                    }
                }

            }
            else {
                telemetry.addLine("Don't see tag of interest :(");

                if(tagOfInterest == null) {
                    telemetry.addLine("(The tag has never been seen)");
                }
                else {
                    telemetry.addLine("\nBut we HAVE seen the tag before; last seen at:");
                    tagToTelemetry(tagOfInterest);
                }

            }

            telemetry.update();
            sleep(20);
        }

        if (opModeIsActive()) {
            drive.followTrajectorySequence(preload);
            drive.followTrajectorySequence(cycleOne);
            drive.followTrajectorySequence(cycleTwo);
            drive.followTrajectorySequence(cycleThree);
            telemetry.addData("id",tagOfInterest.id);
            if (tagOfInterest.id != Left) {
                drive.followTrajectorySequence(cycleFour);
            }
            if(tagOfInterest.id == Left) {
                drive.followTrajectorySequence(parkOne);
            }
            else if(tagOfInterest.id == Middle) {
                drive.followTrajectory(parkTwo1);
                drive.followTrajectory(parkTwo2);
            }
            else {
                drive.followTrajectory(parkThree1);
                drive.followTrajectory(parkThree2);
            }
        }
    }

    //More Camera Stuff
    void tagToTelemetry(AprilTagDetection detection)
    {
        telemetry.addLine(String.format("\nDetected tag ID=%d", detection.id));
        telemetry.addLine(String.format("Translation X: %.2f feet", detection.pose.x*FEET_PER_METER));
        telemetry.addLine(String.format("Translation Y: %.2f feet", detection.pose.y*FEET_PER_METER));
        telemetry.addLine(String.format("Translation Z: %.2f feet", detection.pose.z*FEET_PER_METER));
        telemetry.addLine(String.format("Rotation Yaw: %.2f degrees", Math.toDegrees(detection.pose.yaw)));
        telemetry.addLine(String.format("Rotation Pitch: %.2f degrees", Math.toDegrees(detection.pose.pitch)));
        telemetry.addLine(String.format("Rotation Roll: %.2f degrees", Math.toDegrees(detection.pose.roll)));
    }
}

