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

@Autonomous(name="Right Blue")
public class blueRight extends LinearOpMode {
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
        double armPosMedUp = 0.665;
        double armLowPosUp = 0.7275;
        double armCyclePosUp = 0.78;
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

        //Starting Position
        Pose2d startPose = new Pose2d(-64.75, -41, Math.toRadians(270));
        drive.setPoseEstimate(startPose);
        //setting up trajectory to deposit preload

        TrajectorySequence toHigh = drive.trajectorySequenceBuilder(startPose)
                .strafeLeft(2)
                .UNSTABLE_addDisplacementMarkerOffset(5, () ->{
                    gripper.setPosition(gripClamped);
                })
                .splineToLinearHeading(new Pose2d(-56.25, -14.25), Math.toRadians(270))
                .UNSTABLE_addDisplacementMarkerOffset(10, () -> {
                    sliderLeft.setPosition(1 - sliderPosUp);
                    sliderRight.setPosition(sliderPosUp);
                })
                .UNSTABLE_addDisplacementMarkerOffset(20, () -> {
                    leftArm.setPosition(armPosUp);
                    rightArm.setPosition(armPosUp);
                })

                .lineToLinearHeading(new Pose2d(-12.75,-10.5, Math.toRadians(315)))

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
                .lineToLinearHeading(new Pose2d(-12.25,-50,Math.toRadians(90)))

                .back(2.25)
                .waitSeconds(0.25)
                .addTemporalMarker(()-> {
                    leftArm.setPosition(armCyclePosDn);
                    rightArm.setPosition(armCyclePosDn);
                })
                .waitSeconds(0.15)
                .addTemporalMarker( () -> {
                    gripper.setPosition(gripClamped);
                })
                .waitSeconds(0.25)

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
                .lineToLinearHeading(new Pose2d(-7.25,-41.25, Math.toRadians(320)))
                .waitSeconds(0.15)
                .addTemporalMarker(() -> {
                    gripper.setPosition(0);
                })
                .waitSeconds(0.15)
                .back(2.25)
                .build();

        //Setting up for second cycle
        TrajectorySequence cycleTwo = drive.trajectorySequenceBuilder(cycleOne.end())
                .UNSTABLE_addDisplacementMarkerOffset(5,()-> {
                    gripper.setPosition(0.15);
                    leftArm.setPosition(armCyclePosUp);
                    rightArm.setPosition(armCyclePosUp);
                })
                .UNSTABLE_addDisplacementMarkerOffset(10,()->{
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                .lineToLinearHeading(new Pose2d(-11,-50.25,Math.toRadians(90)))

                .back(2.25)
                .addTemporalMarker(() -> {
                    leftArm.setPosition(0.8275);
                    rightArm.setPosition(0.8275);
                })

                .back(2.25)
                .addTemporalMarker(()-> {
                    leftArm.setPosition(0.84);
                    rightArm.setPosition(0.84);
                })
                .waitSeconds(0.25)
                .addTemporalMarker(() -> {
                    gripper.setPosition(gripClamped);
                })
                .waitSeconds(0.25)

                .addTemporalMarker(() -> {
                    sliderLeft.setPosition(1-sliderPosUp);
                    sliderRight.setPosition(sliderPosUp);
                })
                .forward(2.25)
                .addTemporalMarker(() -> {
                    leftArm.setPosition(armPosUp);
                    rightArm.setPosition(armPosUp);
                })

                .lineToLinearHeading(new Pose2d (-9,-35.25, Math.toRadians(220)))
                .back(3)
                .addTemporalMarker(() -> {
                    gripper.setPosition(0);
                })
                .waitSeconds(0.15)
                .build();


        //Setting up trajectory for cycle 3
        Trajectory cycleThree1 = drive.trajectoryBuilder(cycleTwo.end())
                .forward(6)
                .build();

        Trajectory cycleThree2  = drive.trajectoryBuilder(cycleThree1.end())
                .addDisplacementMarker(6,() -> {
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                    leftArm.setPosition(0.79);
                    rightArm.setPosition(0.79);
                    gripper.setPosition(0.15);
                })
                .lineToLinearHeading(new Pose2d(-10,-50.5,Math.toRadians(90)))
                .build();

        Trajectory cycleThree3 = drive.trajectoryBuilder(cycleThree2.end())
                .back(2.5)
                .addDisplacementMarker(()-> {
                    leftArm.setPosition(0.84);
                    rightArm.setPosition(0.84);
                })
                .build();
//clamp
        Trajectory cycleThree4 = drive.trajectoryBuilder(cycleThree3.end())
                .addDisplacementMarker(() -> {
                    sliderLeft.setPosition(1-sliderPosUp);
                    sliderRight.setPosition(sliderPosUp);
                })
                .forward(2.15)
                .addDisplacementMarker(() -> {
                    leftArm.setPosition(armLowPosUp);
                    rightArm.setPosition(armLowPosUp);
                })
                .build();

        Trajectory cycleThree5 = drive.trajectoryBuilder(cycleThree4.end())
                .splineTo(new Vector2d (-7,-36.5), Math.toRadians(40))
                .addDisplacementMarker(3,() -> {
                    sliderLeft.setPosition(1-sliderMedPosUp);
                    sliderRight.setPosition(sliderMedPosUp);
                })
                .build();
//release
        Trajectory parkOne1 = drive.trajectoryBuilder(cycleThree4.end())
                .forward(3)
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
                .splineToLinearHeading(new Pose2d(-6,-14),Math.toRadians(90))
                .build();

        Trajectory parkTwo1 = drive.trajectoryBuilder(cycleThree4.end())
                .forward(3)
                .addDisplacementMarker(5,() -> {
                    leftArm.setPosition(armPosDn);
                    rightArm.setPosition(armPosDn);
                })
                .build();
        Trajectory parkTwo2 = drive.trajectoryBuilder(parkTwo1.end())
                .splineToLinearHeading(new Pose2d(-6,-48),Math.toRadians(90))
                .build();

        Trajectory parkThree1 = drive.trajectoryBuilder(cycleThree4.end())
                .back(3)
                .addDisplacementMarker(5,() -> {
                    leftArm.setPosition(armPosDn);
                    rightArm.setPosition(armPosDn);
                })
                .build();

        Trajectory parkThree2 = drive.trajectoryBuilder(parkThree1.end())
                .addTemporalMarker(2,() -> {
                    sliderLeft.setPosition(1 - sliderPosDn);
                    sliderRight.setPosition(sliderPosDn);
                })
                .lineToLinearHeading(new Pose2d(-12,-62,Math.toRadians(90)))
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

//            drive.followTrajectory(cycleOne1);
//            drive.followTrajectory(cycleOne2);
//            sleep(250);
//            gripper.setPosition(gripClamped);
//            sleep(250);
//            drive.followTrajectory(cycleOne3);
//            drive.followTrajectory(cycleOne4);
//
//            drive.followTrajectory(cycleTwo1);
//            drive.followTrajectory(cycleTwo2);
//            drive.followTrajectory(cycleTwo3);
//            sleep(250);
//            gripper.setPosition(gripClamped);
//            sleep(250);
//            drive.followTrajectory(cycleTwo4);
//            drive.followTrajectory(cycleTwo5);
//            sleep(250);
//            gripper.setPosition(0);
//            sleep(250);
//
//            drive.followTrajectory(cycleThree1);
//            drive.followTrajectory(cycleThree2);
//            drive.followTrajectory(cycleThree3);
//            sleep(250);
//            gripper.setPosition(gripClamped);
//            sleep(250);
//            drive.followTrajectory(cycleThree4);
//            drive.followTrajectory(cycleThree5);
//            sleep(250);
//            gripper.setPosition(0);
//            sleep(250);
//
//            if (park == 1) {
//                drive.followTrajectory(parkOne1);
//                drive.followTrajectory(parkOne2);
//            }
//            else if (park == 2) {
//                drive.followTrajectory(parkTwo1);
//                drive.followTrajectory(parkTwo2);
//                sleep(500);
//                sliderLeft.setPosition(1 - sliderPosDn);
//                sliderRight.setPosition(sliderPosDn);
//            }else if (park == 3){
//                drive.followTrajectory(parkThree1);
//                drive.followTrajectory(parkThree2);
//            }
            sleep(500);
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
            Core.inRange(mat, lowGreen, highGreen, mat);
            Mat subMat = mat.submat(ROI);
            ROIVal = Core.sumElems(subMat).val[0] / ROI.area() / 255;
//            return mat;
            if (ROIVal > 0.3) {
                location = Power_Play.Location.Green;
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
                    Core.inRange(mat, lowBlue, highBlue, mat);
                    Mat subMat2 = mat.submat(ROI);
                    ROIVal = Core.sumElems(subMat2).val[0] / ROI.area() / 255;
                    location = Power_Play.Location.Blue;
                    return mat;
                }
            }
        }
    }
}

