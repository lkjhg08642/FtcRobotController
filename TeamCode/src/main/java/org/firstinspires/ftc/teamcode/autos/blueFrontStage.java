package org.firstinspires.ftc.teamcode.autos;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.PropDetection;
import org.firstinspires.ftc.teamcode.drive.PigeonConfig;
import org.firstinspires.ftc.teamcode.drive.TwoWheelTrackingLocalizer;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;

import java.util.HashMap;

@Autonomous (name = "blueFrontStage")
public class blueFrontStage extends LinearOpMode {
    String model = "blue_prop.tflite";
    HashMap<int[], String> coords;
    PropDetection detection;

    double armsDown = 0.037;
    double armsMoving = 0;
    double armsUp = 0.55;
    double slidesUpLow = 510;

    double slidesUpMiddle = 700;
    double slidesHighEnough = 1200;
    double slidesDown = 2;
    double intakeClosed = 0.22;
    double intakeDeposit = 0;

    // road runner/april tag variables
    double posBoardLeft = 45.5;
    double posBoardMid = 38.8;
    double posBoardRight = 31.5;
    double posBoardY = 55;

    boolean pixelDeposited = false;
    int id = 0;
    ElapsedTime timer = new ElapsedTime();

    //Declaring Servos and Motors
    Servo arm;
    CRServo intaker;
    Servo intakeControl;
    Servo magnetLifter;

    DcMotorEx lowerSlide;
    DcMotorEx upperSlide;

    DcMotor[] allMotors;

    @Override
    public void runOpMode() throws InterruptedException {

        coords = new HashMap<>();

        coords.put(new int[]{385, 140}, "right"); // 385, 155
        coords.put(new int[]{50, 130}, "middle"); // 80, 135

        detection = new PropDetection(model, coords, hardwareMap.get(WebcamName.class, "webcam"), true);

        PigeonConfig drive = new PigeonConfig(hardwareMap);
        TwoWheelTrackingLocalizer locator = new TwoWheelTrackingLocalizer(hardwareMap, drive);

        upperSlide = hardwareMap.get(DcMotorEx.class, "upperSlide");
        lowerSlide = hardwareMap.get(DcMotorEx.class, "lowerSlide");

        upperSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        upperSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        allMotors = new DcMotor[]{upperSlide, lowerSlide};

        for (DcMotor motor : allMotors){
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        lowerSlide.setDirection(DcMotor.Direction.REVERSE);

        //Configuring Servos
        arm = hardwareMap.servo.get("arm");
        intakeControl = hardwareMap.servo.get("intakeControl");
        intakeControl.setDirection(Servo.Direction.REVERSE);

        //Init Servo Position
        intakeControl.setPosition(intakeDeposit);

        //Init Servo Position

        Pose2d startingPosition = new Pose2d(-63.2,-40, Math.toRadians(0));
        drive.setPoseEstimate(startingPosition);

        TrajectorySequence rightFirst = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75) // 2.75
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.15)
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .lineTo(new Vector2d(-44,-47.5))
                .back(4)
                .strafeLeft(12)
                .forward(34.5)
                .splineTo(new Vector2d(-23.5, 14.5) , Math.toRadians(90)) // start: -13.5, -35.5 (NEW SPLINe!!!!)
//                .turn(Math.toRadians(90))
//                .forward(50)
//                .strafeLeft(10)
                .build();
        //move

        TrajectorySequence rightSecond = drive.trajectorySequenceBuilder(rightFirst.end())
                .UNSTABLE_addTemporalMarkerOffset(0.25, () -> moveSlides(slidesHighEnough, 0.825))
                .strafeTo(new Vector2d(-31, 43))
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(-posBoardRight,posBoardY)) // -34, 55
                //deposit
                .addTemporalMarker(() -> moveSlides(slidesUpMiddle, 0.825))
                .waitSeconds(0.15)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.15)
                .back(2.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .addTemporalMarker(() -> moveSlides(slidesHighEnough, 0.825))
                .waitSeconds(0.15)
                //park
                .UNSTABLE_addDisplacementMarkerOffset(0.5, () -> arm.setPosition(armsMoving))
                .back(4)
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(-13.5,49.25))
                .build();

        TrajectorySequence middleFirst = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75) // 2.75
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.25)
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .lineTo(new Vector2d(-34,-40.25))
                .back(4)
                .turn(Math.toRadians(90))
                .forward(45) // 40
                .build();

        TrajectorySequence middleSecond = drive.trajectorySequenceBuilder(middleFirst.end())
                .UNSTABLE_addTemporalMarkerOffset(0.15, () -> moveSlides(slidesHighEnough, 0.825))
                .lineToLinearHeading(new Pose2d(-40, 43, Math.toRadians(90)))
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(-posBoardMid,posBoardY))
                //deposit
                .addTemporalMarker(() -> moveSlides(slidesUpMiddle, 0.825))
                .waitSeconds(0.25)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.15)
                .back(2.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .addTemporalMarker(() -> moveSlides(slidesHighEnough, 0.825))
                .waitSeconds(0.35)
                //park
                .UNSTABLE_addDisplacementMarkerOffset(0.5, () -> arm.setPosition(armsMoving))
                .back(4)
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(-13.5,49.25))
                .forward(4)
                .build();

        TrajectorySequence leftFirst = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75) // 2.75
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.25)
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .splineTo(new Vector2d(-41,-32.5), Math.toRadians(60))
                .back(8)
                .lineToLinearHeading(new Pose2d(-62, -36, Math.toRadians(90)))
                .lineTo(new Vector2d(-62, 15))
                .strafeRight(10)
                .build();

        TrajectorySequence leftSecond = drive.trajectorySequenceBuilder(leftFirst.end())
                //Deposit step
                .UNSTABLE_addTemporalMarkerOffset(0.25, () -> moveSlides(slidesHighEnough, 0.825))
                .lineToLinearHeading(new Pose2d(-42.5, 43, Math.toRadians(90)))
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(-posBoardLeft,posBoardY))
                .addTemporalMarker(() -> moveSlides(slidesUpMiddle, 0.825))
                //Deposit
                .waitSeconds(0.15)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.25)
                .back(2.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .addTemporalMarker(() -> moveSlides(slidesHighEnough, 0.825))
                .waitSeconds(0.35)
                //park
                .UNSTABLE_addDisplacementMarkerOffset(0.5, () -> arm.setPosition(armsMoving))
                .back(4)
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(-13.5,49.25))
                .forward(4)
                .build();




        waitForStart();
        if (opModeIsActive()) {
            String location = detection.locationOfProp();
            telemetry.addLine(String.format("detected: %s", location));
            telemetry.update();
            // from right to left
            int[] aprilTagIDs = {3, 2, 1};
            TrajectorySequence[] firstSeq = {rightFirst, middleFirst, leftFirst};
            TrajectorySequence[] secondSeq = {rightSecond, middleSecond, leftSecond};

            int index = 2; // default left
            if (location != null && location.equals("right")) {
                index = 0;
            } else if (location != null && location.equals("middle")) {
                index = 1;
            }
            /*
                right: {
                    april tag id: 1,
                    first seq
                    can see tag?
                    2nd seq
                }
             */

            id = aprilTagIDs[index]; // april tag id
            drive.followTrajectorySequence(firstSeq[index]); // follow first sequence
            timer.reset();
            while(!detection.canSeeAprilTag(id) && timer.seconds() <= 3) {
                telemetry.addLine("waiting");
                telemetry.addData("can see april tag?", detection.canSeeAprilTag(id));
                telemetry.update();
            }
            if (detection.canSeeAprilTag(id)) {
                telemetry.addLine("can see april tag");
                telemetry.update();
            }
            drive.followTrajectorySequence(secondSeq[index]);

//
//            if (location != null && location.equals("right")) {
//                id = 3;
//                //camera.stopRecordingPipeline();
//                drive.followTrajectorySequence(rightFirst);
//                timer.reset();
//                while (!detection.canSeeAprilTag(id) && timer.seconds() <= 6) {
//                    telemetry.addLine("waiting");
//                    telemetry.addData("can see april tag?", detection.canSeeAprilTag(id));
//                    telemetry.update();
//                }
//                if (detection.canSeeAprilTag(id)) {
//                    telemetry.addLine("can see april tag");
//                    telemetry.update();
//                }
//                drive.followTrajectorySequence(rightSecond);
//            }
//            else if (location != null && location.equals("middle")) {
//                id = 2;
//                //camera.stopRecordingPipeline();
//                drive.followTrajectorySequence(middleFirst);
//                timer.reset();
//                while (!detection.canSeeAprilTag(id) && timer.seconds() <= 6) {
//
//                }
//                drive.followTrajectorySequence(middleSecond);
//            }
//            else {
//                //camera.stopRecordingPipeline();
//                id = 1;
//                drive.followTrajectorySequence(leftFirst);
//                timer.reset();
//                while (!detection.canSeeAprilTag(id) && timer.seconds() <= 6) {
//
//                }
//                drive.followTrajectorySequence(leftSecond);
////                id = 3;
//            }

        }
    }


    public void moveSlides(double moveVal, double power) {
        upperSlide.setTargetPosition((int) moveVal);
        lowerSlide.setTargetPosition((int) moveVal);
        upperSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        lowerSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        upperSlide.setPower(power);
        lowerSlide.setPower(power);
    }

}