package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.arcrobotics.ftclib.controller.wpilibcontroller.SimpleMotorFeedforward;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.openftc.easyopencv.OpenCvWebcam;

import java.util.List;

@TeleOp(name = "wow teleop")
public class cc_teleop extends OpMode {
    // Setting Lift States
    public enum LiftState {
        LIFT_SLIDES,
        MOVE_ARMS,
        SET_SLIDES_TO_POSITION,
        INTAKE_MOVING,
        MOVE_ARMS_BACK,
        SlIDES_HIGH,
        LOWER_SLIDES,
        INTAKE_DOWN,
        INTAKING
    }

    LiftState liftState = LiftState.LIFT_SLIDES;

    PropDetection detections;
    String model = "ground_pixel_v2.tflite";

    double kV = 0.0175;
    double kA = 0.0015;
    double kS = 0;
    SimpleMotorFeedforward feedforward = new SimpleMotorFeedforward(kS, kV, kA);

    // Declaring Constants
    final double ARMS_DOWN_POS = 0.05;
    final double ARMS_MOVING_POS = 0;
    final double ARMS_UP_POS = 0.535;
    final double SLIDE_HIGH_ENOUGH = 1200;
    final double SLIDES_UP_LOW_POS = 800;
    final double SLIDES_UP_MEDIUM_POS = 1170;
    final double SLIDES_UP_HIGH_POS = 1690;
    final double SLIDES_DOWN_POS = 2;
    final double INTAKE_OPEN_POS = 0;
    final double INTAKE_CLOSED_POS = 0.22;
    final double SLIDES_MOVE_OFFSET = 500;
    final double MOVE_ARMS_BACK_TIME = 0.5;
    final double LOWER_SLIDES_TIME = 0.25;
    final double ANGLE_THRESHOLD = 15;

    // Declaring Variables
    boolean close = false;
    boolean armUp = false;
    boolean depositing = false;
    boolean slidesUp = false;

    ElapsedTime slidesTimer = new ElapsedTime();
    ElapsedTime armsTimer = new ElapsedTime();

    Gamepad currentGamepad1 = new Gamepad();
    Gamepad previousGamepad1 = new Gamepad();

    // April Tag Stuff
    private VisionPortal visionPortal;
    private static final boolean USE_WEBCAM = true; // true for webcam, false for phone camera
    private AprilTagProcessor aprilTag;

    // Declaring Servos and Motors
    Servo arm;
    CRServo leftBelt;
    CRServo rightBelt;
    Servo intakeControl;
    Servo stopper;

    DcMotorEx topLeft;
    DcMotorEx bottomLeft;
    DcMotorEx topRight;
    DcMotorEx bottomRight;
    DcMotorEx lowerSlide;
    DcMotorEx upperSlide;

    public void init() {
        slidesTimer.reset();

        initAprilTag();
        detections = new PropDetection(model, hardwareMap.get(WebcamName.class, "webcam 2"), "pixel");

        // Configuring Motors
        topLeft = hardwareMap.get(DcMotorEx.class, "topLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class, "bottomLeft");
        topRight = hardwareMap.get(DcMotorEx.class, "topRight");
        bottomRight = hardwareMap.get(DcMotorEx.class, "bottomRight");

        upperSlide = hardwareMap.get(DcMotorEx.class, "upperSlide");
        lowerSlide = hardwareMap.get(DcMotorEx.class, "lowerSlide");


        topLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);
        lowerSlide.setDirection(DcMotor.Direction.REVERSE);

        upperSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        upperSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        DcMotor[] allMotors;
        allMotors = new DcMotor[]{topLeft, topRight, bottomRight, bottomLeft, upperSlide, lowerSlide};
        for (DcMotor motor : allMotors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Configuring Servos
        arm = hardwareMap.servo.get("arm");
        leftBelt = hardwareMap.crservo.get("leftBelt");
        rightBelt = hardwareMap.crservo.get("rightBelt");

        intakeControl = hardwareMap.servo.get("intakeControl");
        stopper = hardwareMap.servo.get("launcher");

        intakeControl.setDirection(Servo.Direction.REVERSE);

        // Init Servo Position
        arm.setPosition(ARMS_MOVING_POS);
        intakeControl.setPosition(INTAKE_OPEN_POS);
        stopper.setPosition(0.1);
    }

    public void loop() {

        // Copying previous gamepad inputs
        previousGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);

        // Automated Outtaking
        switch (liftState) {
            case LIFT_SLIDES:
                if (gamepad2.dpad_up) {
                    slidesUp = true;
                    //arm.setPosition(ARMS_MOVING_POS);
                    intakeControl.setPosition(INTAKE_CLOSED_POS);
                    moveSlides(SLIDE_HIGH_ENOUGH, 1);
                    slidesTimer.reset();
                    liftState = LiftState.MOVE_ARMS;
                } else if (gamepad1.left_bumper) {
                    liftState = LiftState.INTAKING;
                }
                break;

            case MOVE_ARMS:
                //if (slidesTimer.seconds() >= 2) {
                if (upperSlide.getCurrentPosition()>= SLIDE_HIGH_ENOUGH){
                    arm.setPosition(ARMS_UP_POS);
                    armsTimer.reset();
                    liftState = LiftState.SET_SLIDES_TO_POSITION;
                }
                break;

            case SET_SLIDES_TO_POSITION:
                if (armsTimer.seconds() >= 1) {
                    moveSlides(SLIDES_UP_LOW_POS, 0.8);
                    liftState = LiftState.INTAKE_MOVING;
                }
                break;

            case INTAKE_MOVING:
                if (gamepad2.left_bumper)
                    moveSlides(SLIDES_UP_MEDIUM_POS + (-gamepad2.left_stick_y) * SLIDES_MOVE_OFFSET, 0.6);
                else if (gamepad2.right_bumper)
                    moveSlides(SLIDES_UP_HIGH_POS, 0.6);
                else
                    moveSlides(SLIDES_UP_LOW_POS + (-gamepad2.left_stick_y) * SLIDES_MOVE_OFFSET, 0.6);
                //moveSlides(SLIDES_UP_LOW_POS + gamepad2.left_trigger * SLIDES_MOVE_OFFSET + gamepad2.right_trigger * SLIDES_MOVE_OFFSET, 0.6);

                if (gamepad2.dpad_down) {
                    intakeControl.setPosition(INTAKE_CLOSED_POS);
                    liftState = LiftState.SlIDES_HIGH;
                }
                break;

            case SlIDES_HIGH:
                if (lowerSlide.getCurrentPosition() < SLIDE_HIGH_ENOUGH) {
                    moveSlides(SLIDE_HIGH_ENOUGH, 1);
                    slidesTimer.reset();
                    liftState = LiftState.MOVE_ARMS_BACK;
                }
                break;

            case MOVE_ARMS_BACK:
                if (slidesTimer.seconds() >= MOVE_ARMS_BACK_TIME) {
                    arm.setPosition(ARMS_MOVING_POS);
                    armsTimer.reset();
                    liftState = LiftState.LOWER_SLIDES;
                }
                break;

            case LOWER_SLIDES:
                if (armsTimer.seconds() >= LOWER_SLIDES_TIME) {
                    moveSlides(SLIDES_DOWN_POS, 1);
                    slidesTimer.reset();
                    liftState = LiftState.INTAKE_DOWN;
                }
                break;

            case INTAKE_DOWN:
                if (slidesTimer.seconds() >= 1) {
                    intakeControl.setPosition(INTAKE_OPEN_POS);
                    slidesUp = false;
                    liftState = LiftState.LIFT_SLIDES;
                }
                break;

            case INTAKING:
                if (detections.xLocation() < 320) {
                    while (detections.xLocation() < 310 && detections.xLocation() != 800) {
                        strafeMotors(-12, 0.125);
                    }
                    gamepad1.rumble(50);
                    gamepad2.rumble(50);
                } else if (detections.xLocation() > 320) {
                    while (detections.xLocation() > 340 && detections.xLocation() != 800) {
                        strafeMotors(12, 0.125);
                    }
                    gamepad1.rumble(50);
                    gamepad2.rumble(50);
                }
                strafeMotors(0, 0);
                liftState = LiftState.LIFT_SLIDES;
                break;
        }

        // Driver Controls
        if (gamepad1.left_trigger > 0) {
            // Micro Controls
            topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.2);
            topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.2);
            bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.2);
            bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.2);
        } else {
            // Regular Speed
            topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x));
            topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x));
            bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x));
            bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x));
        }

        try {
            if (isNotAngled() && !close) {
                gamepad1.rumble(50);
                close = true;
            } else
                close = false;
        } catch (Exception e) {
            telemetry.addLine("April Tags had an accident");
        }

        // Intake Outtake
        if (gamepad2.circle) {
            intakeControl.setPosition(INTAKE_CLOSED_POS);
        }
        if (gamepad2.cross) {
            intakeControl.setPosition(INTAKE_OPEN_POS);
        }

        leftBelt.setPower(-gamepad2.right_stick_y);
        rightBelt.setPower(gamepad2.right_stick_y);

        // Arm
        if (currentGamepad1.right_bumper && !previousGamepad1.right_bumper) {
            armUp = !armUp;
            depositing = false;
        }
        else {
            depositing = true;
        }

        if (armUp && !depositing)
            moveSlides(1300, 0.8);
        else if (!depositing)
            moveSlides(330, 0.7);


        if (gamepad1.touchpad)
            stopper.setPosition(0.3);
        else
            stopper.setPosition(0.1);

        if (gamepad1.dpad_left)
            arm.setPosition(ARMS_DOWN_POS);
        else if (!slidesUp)
            arm.setPosition(ARMS_MOVING_POS);



        telemetry.addData("lift state", liftState);
        telemetry.addData("slideEncoder value", lowerSlide.getCurrentPosition());
        telemetry.update();
    }

    public void moveSlides(double moveVal, double power) {
        upperSlide.setTargetPosition((int) moveVal);
        lowerSlide.setTargetPosition((int) moveVal);
        upperSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        lowerSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        upperSlide.setPower(power);
        lowerSlide.setPower(power);
    }

    public void strafeMotors(double vel, double accel) {
        double power = feedforward.calculate(vel, accel);
        topLeft.setPower(-power);
        bottomLeft.setPower(power);
        topRight.setPower(power);
        bottomRight.setPower(-power);
    }

    public void resetMotorBehavior() {
        upperSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    }

    private void initAprilTag() {
        // Create the AprilTag processor.
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagOutline(true)
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getCenterStageTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setLensIntrinsics(814.854, 814.854, 330.682, 231.162)
                .build();

        // Create the vision portal by using a builder.
        VisionPortal.Builder builder = new VisionPortal.Builder();

        // Set the camera (webcam vs. built-in RC phone camera).
        if (USE_WEBCAM) {
            builder.setCamera(hardwareMap.get(WebcamName.class, "webcam"));
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }

        // Choose a camera resolution. Not all cameras support all resolutions.
        builder.setCameraResolution(new Size(640, 480));

        // Enable the RC preview (LiveView).  Set "false" to omit camera monitoring.
        builder.enableLiveView(false);

        // Set the stream format; MJPEG uses less bandwidth than default YUY2.
        // builder.setStreamFormat(VisionPortal.StreamFormat.YUY2);

        // Choose whether or not LiveView stops if no processors are enabled.
        // If set "true", monitor shows solid orange screen if no processors enabled.
        // If set "false", monitor shows camera view without annotations.
        builder.setAutoStopLiveView(false);

        // Set and enable the processor.
        builder.addProcessor(aprilTag);

        // Build the Vision Portal, using the above settings.
        visionPortal = builder.build();

        // Disable or re-enable the aprilTag processor at any time.
        visionPortal.setProcessorEnabled(aprilTag, true);
    }

    private boolean isNotAngled() {

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        telemetry.addData("# AprilTags Detected", currentDetections.size());
        double total = 0;
        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            telemetry.addLine(String.format("\n==== Centered (ID %d)", detection.id));
            telemetry.addLine(String.format("\n==== (ID %d) %s", detection.id, detection.metadata.name));
            telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
            telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
            telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
            total += Math.abs(detection.ftcPose.yaw);
        } // end for() loop
        return total / currentDetections.size() <= ANGLE_THRESHOLD;
    }
}