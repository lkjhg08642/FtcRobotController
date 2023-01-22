package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.acmerobotics.roadrunner.trajectory.Trajectory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.drive.PenguinRobotConfig;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvPipeline;
import org.openftc.easyopencv.OpenCvWebcam;

@Autonomous(name="Left Red")
public class redLeft extends LinearOpMode {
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

        double armPosUp = 0.5;
        double armPosMedUp = 0.66;
        double armLowPosUp = 0.7275;
        double armCyclePosUp = 0.785;
        double armCyclePosDn = 0.815;
        double armPosDn = 0.012;
        double gripClamped = 0.35;

        OpenCvWebcam webcam;
        Power_Play pipeline;

        //Pipline Setup
        int cameraMonitorViewId = hardwareMap.appContext.getResources().getIdentifier("cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
        webcam = OpenCvCameraFactory.getInstance().createWebcam(hardwareMap.get(WebcamName.class, "webcam"), cameraMonitorViewId);
        pipeline = new Power_Play();
        webcam.setPipeline(pipeline);

        webcam.setMillisecondsPermissionTimeout(2500); // Timeout for obtaining permission is configurable. Set before opening.
        webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                webcam.startStreaming(320, 240, OpenCvCameraRotation.UPSIDE_DOWN);
            }

            @Override
            public void onError(int errorCode) {
            }
        });

        //Init Servo Positions
        sliderLeft.setPosition(1);
        sliderRight.setPosition(0);
        leftArm.setPosition(armPosDn);
        rightArm.setPosition(armPosDn);
        gripper.setPosition(0);

        Pose2d startPose = new Pose2d(64.25, -31.75, Math.toRadians(90));
        drive.setPoseEstimate(startPose);


        //setting up trajectory to deposit preload
        TrajectorySequence toHigh = drive.trajectorySequenceBuilder(startPose)
                .strafeLeft(2.5)
                .UNSTABLE_addDisplacementMarkerOffset(5, () ->{
                    gripper.setPosition(gripClamped);
                })
                .splineToLinearHeading(new Pose2d(56.25, -14.25), Math.toRadians(90))
                .UNSTABLE_addDisplacementMarkerOffset(10, () -> {
                    sliderLeft.setPosition(1 - sliderPosUp);
                    sliderRight.setPosition(sliderPosUp);
                })
                .UNSTABLE_addDisplacementMarkerOffset(20, () -> {
                    leftArm.setPosition(armPosUp);
                    rightArm.setPosition(armPosUp);
                })

                .lineToLinearHeading(new Pose2d(11.75,-10.5, Math.toRadians(225)))

                .back(2)
                .addTemporalMarker(() -> {
                    gripper.setPosition(0);
                })

                .forward(4)
                .build();


        //Setting up trajectory for cycle 1
        TrajectorySequence cycleOne = drive.trajectorySequenceBuilder(toHigh.end())
                .UNSTABLE_addTemporalMarkerOffset(1,()-> {
                    gripper.setPosition(0.15);
                    leftArm.setPosition(armCyclePosUp);
                    rightArm.setPosition(armCyclePosUp);
                })
                .UNSTABLE_addDisplacementMarkerOffset(10,()->{
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                //11.25
                .lineToLinearHeading(new Pose2d(11.25,-50,Math.toRadians(90)))

                .back(3.5)
                .addTemporalMarker(()-> {
                    leftArm.setPosition(armCyclePosDn);
                    rightArm.setPosition(armCyclePosDn);
                })
                .waitSeconds(0.1)
                .addTemporalMarker( () -> {
                    gripper.setPosition(gripClamped);
                })
                .waitSeconds(0.1)

                .addTemporalMarker(() -> {
                    sliderLeft.setPosition(1-sliderPosUp);
                    sliderRight.setPosition(sliderPosUp);
                })
                .forward(2.25)
                .addTemporalMarker(() -> {
                    leftArm.setPosition(armPosMedUp);
                    rightArm.setPosition((armPosMedUp));
                })

                .UNSTABLE_addTemporalMarkerOffset(2,()-> {
                    sliderLeft.setPosition(1 - sliderMedPosUp);
                    sliderRight.setPosition(sliderMedPosUp);
                })
                .lineToLinearHeading(new Pose2d(7.5,-42.5,Math.toRadians(230)))
                .waitSeconds(0.15)
                .addTemporalMarker(() -> {
                    gripper.setPosition(0);
                })
                .waitSeconds(0.25)
                .back(2.25)
                .build();

        //Setting up trajectory for cycle 2
        TrajectorySequence cycleTwo = drive.trajectorySequenceBuilder(cycleOne.end())
                .UNSTABLE_addDisplacementMarkerOffset(5,()-> {
                    gripper.setPosition(0.15);
                    leftArm.setPosition(0.8);
                    rightArm.setPosition(0.8);
                })
                .UNSTABLE_addDisplacementMarkerOffset(10,()->{
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                .lineToLinearHeading(new Pose2d(10.5,-50.25,Math.toRadians(90)))
                .addTemporalMarker(() -> {
                    leftArm.setPosition(0.8275);
                    rightArm.setPosition(0.8275);
                })

                .back(3.75)
                .addTemporalMarker(() -> {
                    leftArm.setPosition(0.835);
                    rightArm.setPosition(0.835);
                })
                .waitSeconds(0.1)
                .addTemporalMarker(() -> {
                    gripper.setPosition(gripClamped);
                })
                .waitSeconds(0.125)

                .addTemporalMarker(() -> {
                    sliderLeft.setPosition(1-sliderPosUp);
                    sliderRight.setPosition(sliderPosUp);
                })
                .forward(2.25)
                .addTemporalMarker(() -> {
                    leftArm.setPosition(armPosUp);
                    rightArm.setPosition(armPosUp);
                })

                .lineToLinearHeading(new Pose2d (9,-35.25, Math.toRadians(320)))
                .back(3)
                .addTemporalMarker(() -> {
                    gripper.setPosition(0);
                })
                .waitSeconds(0.15)
                .build();

        //Setting up for cycle 3
        TrajectorySequence cycleThree = drive.trajectorySequenceBuilder(cycleTwo.end())
                .UNSTABLE_addDisplacementMarkerOffset(6,() -> {
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                    leftArm.setPosition(0.8);
                    rightArm.setPosition(0.8);
                    gripper.setPosition(0.15);
                })
                .lineToLinearHeading(new Pose2d(8,-51,Math.toRadians(90)))

                .back(5)
                .addTemporalMarker(()-> {
                    leftArm.setPosition(0.87);
                    rightArm.setPosition(0.87);
                })

                .waitSeconds(0.1)
                .addTemporalMarker(() -> {
                    gripper.setPosition(gripClamped);
                })
                .waitSeconds(0.1)
                .addTemporalMarker(() -> {
                    sliderLeft.setPosition(1-sliderPosUp);
                    sliderRight.setPosition(sliderPosUp);
                })
                .forward(2.15)
                .addTemporalMarker(() -> {
                    leftArm.setPosition(armLowPosUp);
                    rightArm.setPosition(armLowPosUp);
                })

                .UNSTABLE_addDisplacementMarkerOffset(3,() -> {
                    sliderLeft.setPosition(1-sliderMedPosUp);
                    sliderRight.setPosition(sliderMedPosUp);
                })
                .splineTo(new Vector2d (6,-35.5), Math.toRadians(135))
                .back(1.5)
                .addTemporalMarker(() -> {
                    gripper.setPosition(0);
                })
                .waitSeconds(0.25)
                .build();


        Trajectory parkOne1 = drive.trajectoryBuilder(cycleThree.end())
                .back(3)
                .addDisplacementMarker(5,() -> {
                    leftArm.setPosition(armPosDn);
                    rightArm.setPosition(armPosDn);
                })
                .build();

        Trajectory parkOne2 = drive.trajectoryBuilder(parkOne1.end())
                .addTemporalMarker(2,() -> {
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                .lineToLinearHeading(new Pose2d(12.5,-60,Math.toRadians(90)))
                .build();

        Trajectory parkTwo1 = drive.trajectoryBuilder(cycleThree.end())
                .back(3)
                .addDisplacementMarker(5,() -> {
                    leftArm.setPosition(armPosDn);
                    rightArm.setPosition(armPosDn);
                })
                .build();

        Trajectory parkTwo2 = drive.trajectoryBuilder(parkTwo1.end())
                .lineToLinearHeading(new Pose2d(12.5,-38.5,Math.toRadians(90)))
                .build();

        Trajectory parkThree1 = drive.trajectoryBuilder(cycleThree.end())
                .back(3)
                .addDisplacementMarker(1,() -> {
                    leftArm.setPosition(armPosDn);
                    rightArm.setPosition(armPosDn);
                })
                .build();
        Trajectory parkThree2 = drive.trajectoryBuilder(parkThree1.end())
                .addDisplacementMarker(2,() -> {
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                .splineToLinearHeading(new Pose2d(10.5,-14),Math.toRadians(90))
                .build();

        waitForStart();

        if (opModeIsActive()) {
            //Color Detection
            int park = 3;
            sleep(500);
            telemetry.addData("roi color", pipeline.location);
            telemetry.addData("certainty percent", pipeline.ROIVal);

            telemetry.update();
            if (pipeline.location == Power_Play.Location.Red) {
                park = 1;
            } else if (pipeline.location == Power_Play.Location.Green) {
                park = 2;
            } else if (pipeline.location == Power_Play.Location.Blue) {
                park = 3;
            }
            telemetry.addData("Parking Location", park);
            telemetry.update();

            drive.followTrajectorySequence(toHigh);
            drive.followTrajectorySequence(cycleOne);
            drive.followTrajectorySequence(cycleTwo);
            drive.followTrajectorySequence(cycleThree);
//            drive.followTrajectory(strafe);
//            drive.followTrajectory(toHigh1);
//            drive.followTrajectory(toHigh2);
//            drive.followTrajectory(toHigh3);
//            drive.followTrajectory(toHigh4);
//
//            drive.followTrajectory(cycleOne1);
//            drive.followTrajectory(cycleOne2);
//            sleep(500);
//            gripper.setPosition(gripClamped);
//            sleep(500);
//            drive.followTrajectory(cycleOne3);
//            drive.followTrajectory(cycleOne4);
//
//            drive.followTrajectory(cycleTwo1);
//            drive.followTrajectory(cycleTwo2);
//            drive.followTrajectory(cycleTwo3);
//            sleep(500);
//            gripper.setPosition(gripClamped);
//            sleep(500);
//            drive.followTrajectory(cycleTwo4);
//            drive.followTrajectory(cycleTwo5);
//            sleep(500);
//            gripper.setPosition(0);
//            sleep(500);

            if (park == 1) {
                drive.followTrajectory(parkOne1);
                drive.followTrajectory(parkOne2);
            }else if (park == 2){
                drive.followTrajectory(parkTwo1);
                drive.followTrajectory(parkTwo2);
                sleep(500);
                sliderLeft.setPosition(1 - sliderPosDn);
                sliderRight.setPosition(sliderPosDn);
            }else if (park == 3) {
                drive.followTrajectory(parkThree1);
                drive.followTrajectory(parkThree2);
            }
        }
    }

    //More Camera Stuff
public static class Power_Play extends OpenCvPipeline {
        Mat mat = new Mat();
        double ROIVal;

        public enum Location {
            Red,
            Green,
            Blue
        }

        public Power_Play.Location location;

        static final Rect ROI = new Rect(
                //new Point(45,30),
                //new Point(120,200));

                new Point(65, 150),
                new Point(115, 220));

        //320, 240


        //new Point(200,35),
        //new Point(300,200));
        //bgr
        @Override
        public Mat processFrame(Mat input) {
            Scalar lowRed = new Scalar(0, 0, 100);
            Scalar highRed = new Scalar(80, 90, 255);

            Scalar lowGreen = new Scalar(60, 90, 30);
            Scalar highGreen = new Scalar(150, 225, 100);

            Scalar lowBlue = new Scalar(120, 45, 10);
            Scalar highBlue = new Scalar(255, 100, 50);

            Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2BGR);
            Core.inRange(mat, lowBlue, highBlue, mat);
            Mat subMat = mat.submat(ROI);
            ROIVal = Core.sumElems(subMat).val[0] / ROI.area() / 255;
//            return mat;
            if (ROIVal > 0.3) {
                location = Power_Play.Location.Blue;
                return mat;
            } else {
                Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2BGR);
                Core.inRange(mat, lowRed, highRed, mat);
                Mat subMat1 = mat.submat(ROI);
                ROIVal = Core.sumElems(subMat1).val[0] / ROI.area() / 255;
                if (ROIVal > 0.3) {
                    location = Power_Play.Location.Red;
                    return mat;
                } else {
                    Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2BGR);
                    Core.inRange(mat, lowGreen, highGreen, mat);
                    Mat subMat2 = mat.submat(ROI);
                    ROIVal = Core.sumElems(subMat2).val[0] / ROI.area() / 255;
                    location = Power_Play.Location.Green;
                    return mat;
                }
            }
        }
    }
}

