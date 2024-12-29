package org.firstinspires.ftc.teamcode;

import android.content.SharedPreferences;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.ArrayList;
import java.util.LinkedList;
import java.util.List;
import java.util.Queue;

//TODO: 1.Finish Implementing the different states (remember to time wrist and arm togeether) 2.Add manual controls that are only active in a certain state
@TeleOp(name = "teleop")
public class teleop extends OpMode {

    List<Action> runningActions = new ArrayList<>();
    FtcDashboard dash = FtcDashboard.getInstance();

    ColorRangeSensor colorRangeSensor;
    VoltageSensor batteryVoltage;
    DistanceSensor distance;
    WebcamName webcam;
    cameraNav camera;

    MecanumDrive drive;

    SimpleServo intakeAngle;
    SimpleServo claw;
    SimpleServo intakeExtension;
    SimpleServo leftArm;
    SimpleServo rightArm;
    SimpleServo wrist;
    SimpleServo rightHook;
    SimpleServo leftHook;
    DcMotor topLeftMotor;
    DcMotor bottomLeftMotor;
    DcMotor topRightMotor;
    DcMotor bottomRightMotor;
    DcMotorEx intakeMotor;
    DcMotorEx bottomSlide;
    DcMotorEx topSlide;

    double averageDistance;
    double mult = 1;
    double xDistanceToSpecimen;
    Queue<Double> distanceMeasurements;

    ElapsedTime timer = new ElapsedTime();
    ElapsedTime loopTime = new ElapsedTime();

    ElapsedTime distanceTimer = new ElapsedTime();

    PIDController slidePID = new PIDController(ConstantValues.P, ConstantValues.I, ConstantValues.D);

    int targetPos = 0;
    double currentPos;
    double powerOutput;
    double currentBatteryVoltage;
    boolean isHigh = false;

    enum SampleColor {
        RED, BLUE, YELLOW, NONE
    }
    SampleColor sampleColor = SampleColor.NONE;

    public enum RobotState {
        DRIVING,
        ARMS_DOWN_CLAW_OPEN,
        ARMS_DOWN_CLAW_CLOSED,
        ARMS_OUT_CLAW_CLOSED,
        DEPOSIT,
        OUTTAKE_DOWN,
        SLIDES_DOWN
    }

    RobotState currState = RobotState.DRIVING;

    @Override
    public void init() {
        float[] robotPos = {0, 0, (float) Math.toRadians(90)};//getRobotPos();
        drive = new MecanumDrive(hardwareMap, new Pose2d(robotPos[0], robotPos[1], robotPos[2]));
        webcam = hardwareMap.get(WebcamName.class, "Webcam 2");
        camera = new cameraNav(webcam, true);

        topLeftMotor = hardwareMap.dcMotor.get("frontLeft");
        bottomLeftMotor = hardwareMap.dcMotor.get("bottomLeft");
        topRightMotor = hardwareMap.dcMotor.get("frontRight");
        bottomRightMotor = hardwareMap.dcMotor.get("bottomRight");

//        topLeftMotor.setDirection(DcMotorEx.Direction.REVERSE);
//        bottomLeftMotor.setDirection(DcMotorEx.Direction.REVERSE);

        DcMotor[] motors = {topLeftMotor, bottomLeftMotor, topRightMotor, bottomRightMotor};
        for (DcMotor motor : motors)
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        //colorSensor = hardwareMap.get(ColorSensor.class, "Color Sensor");
        colorRangeSensor = hardwareMap.get(ColorRangeSensor.class, "ColorSensor");
        colorRangeSensor.enableLed(true);
        distance = hardwareMap.get(DistanceSensor.class, "distance");
        distanceMeasurements = new LinkedList<>();

        batteryVoltage = hardwareMap.voltageSensor.iterator().next();

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        bottomSlide = hardwareMap.get(DcMotorEx.class, "bottomSlideMotor");
        topSlide = hardwareMap.get(DcMotorEx.class, "topSlideMotor");

        topSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        bottomSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        bottomSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        topSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        bottomSlide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        topSlide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        currentPos = topSlide.getCurrentPosition();

        intakeAngle = new SimpleServo(hardwareMap, "intakeAngle", 0, 355);
        claw = new SimpleServo(hardwareMap, "claw", 0, 100);
        wrist = new SimpleServo(hardwareMap, "wrist", 0, 355);
        intakeExtension = new SimpleServo(hardwareMap, "intakeExtension", 20, 355);
        leftArm = new SimpleServo(hardwareMap, "leftArm", 0, 355);
        rightArm = new SimpleServo(hardwareMap, "rightArm", 0, 355);
        rightHook = new SimpleServo(hardwareMap, "rightHook", 0, 355);
        leftHook = new SimpleServo(hardwareMap, "leftHook", 0, 355);

        intakeAngle.setInverted(true);
        intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_UP);
        claw.setInverted(true);
        claw.turnToAngle(ConstantValues.CLAW_OPEN);
        intakeExtension.setInverted(true);
        intakeExtension.turnToAngle(ConstantValues.EXTENDED_ANGLE_INIT);

        leftArm.setInverted(true);
        rightArm.setInverted(true);
        leftArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT);
        rightArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT);

        leftHook.setInverted(true);
        leftHook.turnToAngle(0);
        rightHook.turnToAngle(0);

        wrist.setInverted(true);
        wrist.turnToAngle(ConstantValues.WRIST_ANGLE_INIT);

        currentBatteryVoltage = batteryVoltage.getVoltage();

        timer.reset();
    }

    @Override
    public void loop() {
        loopTime.reset();
        drive.updatePoseEstimate();
        getSpecimenLocations();
        TelemetryPacket packet = new TelemetryPacket();
//        telemetry.addData("Slide Power:", powerOutput);
//        telemetry.addData("Current State:", currState);
        telemetry.addData("x", drive.pose.position.x);
        telemetry.addData("y", drive.pose.position.y);
        telemetry.addData("heading (deg)", Math.toDegrees(drive.pose.heading.toDouble()));
//        telemetry.addData("Loop Time:", loopTime.milliseconds());
//        telemetry.addData("arm angle:", leftArm.getAngle());
//        telemetry.addData("SAMPLE COLOR:", sampleColor);
        telemetry.addData("Sample Distance (CM):", colorRangeSensor.getDistance(DistanceUnit.CM));
        telemetry.addData("Sample Distance (MM):", colorRangeSensor.getDistance(DistanceUnit.MM));

//        telemetry.addData("slide position:", topSlide.getCurrentPosition());

        //drivetrain stuff here
        if (gamepad1.left_bumper){
            mult = ConstantValues.SLOWMODE;
        }else {
            mult = 1;
        }
        topLeftMotor.setPower((gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x)*mult);
        bottomLeftMotor.setPower((gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x)*mult);
        topRightMotor.setPower((gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x)*mult);
        bottomRightMotor.setPower((gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x)*mult);

        if (currState == RobotState.DRIVING && gamepad2.triangle) {
            if (gamepad1.left_bumper)
                targetPos = ConstantValues.UP_HANG_POS;
            else if (gamepad1.right_bumper)
                targetPos = ConstantValues.LOW_HANG_POS;
        }

        if (gamepad1.a) {
            double disFrom90 = Math.abs(drive.pose.heading.toDouble() - 90);
            double disFromNeg90 = Math.abs(drive.pose.heading.toDouble() + 90);
            int angle = 90;
            if (disFrom90 > disFromNeg90)
                angle = -90;
            Actions.runBlocking(new SequentialAction(drive.actionBuilder(drive.pose).turnTo(Math.toRadians(angle)).build()));
            getSpecimenLocations();
            Actions.runBlocking((new SequentialAction(drive.actionBuilder(drive.pose)
                                                           .strafeTo(new Vector2d(
                                                                 drive.pose.position.x + xDistanceToSpecimen,
                                                                 drive.pose.position.y))
                                                         .build()
            )));
        }

//        updateActions(packet);

        //Intake Stuff
        moveSlides();
        if (!gamepad2.square) {
            intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_UP);
        } else {
            intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_DOWN);
        }
        if (gamepad2.left_trigger > 0) {
            intakeExtension.turnToAngle(ConstantValues.EXTENDED_ANGLE);
        } else {
            intakeExtension.turnToAngle(ConstantValues.EXTENDED_ANGLE_INIT);
        }

        intakeMotor.setPower(gamepad2.right_stick_y);

        switch (currState) {
            case DRIVING:
                //default driving states
                /*if (gamepad2.dpad_down) {
                    intakeExtension.turnToAngle(ConstantValues.EXTENDED_ANGLE);
                    timer.reset();
                    currState = RobotState.INTAKE_OUT_DOWN;
                } else */
                if (gamepad2.left_bumper || gamepad2.right_bumper) {
                    isHigh = gamepad2.left_bumper;
                    currState = RobotState.ARMS_DOWN_CLAW_OPEN;
                }
                break;

//            case INTAKE_OUT_DOWN:
//                if (!gamepad2.dpad_down) {
//                    intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_UP);
//                    currState = RobotState.INTAKE_OUT_UP;
//                }
//                break;
//
//            case INTAKE_OUT_UP:
//                intakeExtension.turnToAngle(ConstantValues.EXTENDED_ANGLE_INIT);
//                currState = RobotState.DRIVING;
//                break;

            case ARMS_DOWN_CLAW_OPEN:
                claw.turnToAngle(ConstantValues.CLAW_CLOSED);
                timer.reset();
                currState = RobotState.ARMS_DOWN_CLAW_CLOSED;
                break;

            case ARMS_DOWN_CLAW_CLOSED:
                //TODO: ADD slides and arm logic
                if (timer.seconds() > ConstantValues.TIME_CLAW_CLOSE) {
                    if (isHigh)
                        targetPos = ConstantValues.HIGH_BASKET_POS;
                    else
                        targetPos = ConstantValues.BOTTOM_POS;
                    timer.reset();
                    currState = RobotState.ARMS_OUT_CLAW_CLOSED;
                }
                break;

            case ARMS_OUT_CLAW_CLOSED:
                if (isHigh) {
                    if (currentPos >= ConstantValues.ARM_SLIDE_HEIGHT_THRESHOLD) {
                        turnArm(ConstantValues.OUTTAKE_HIGH_BASKET);
                        wrist.turnToAngle(ConstantValues.WRIST_ANGLE_DEPOSIT);
                        currState = RobotState.DEPOSIT;
                    }
                }
                else {
                    turnArm(ConstantValues.OUTTAKE_SPECIMEN);
                    wrist.turnToAngle(ConstantValues.WRIST_ANGLE_STRAIGHT);
                    claw.turnToAngle(ConstantValues.CLAW_SPECIMEN);
                    currState = RobotState.DEPOSIT;
                }
                break;

            case DEPOSIT:
                if (gamepad2.dpad_down) {
                    timer.reset();
                    currState = RobotState.OUTTAKE_DOWN;
                }

                if (gamepad2.circle) {
                    claw.turnToAngle(ConstantValues.CLAW_OPEN);
                } else if (gamepad2.cross) {
                    claw.turnToAngle(ConstantValues.CLAW_CLOSED);
                }

                if (gamepad2.right_bumper) {
                    targetPos = ConstantValues.BOTTOM_POS;
                    wrist.turnToAngle(ConstantValues.WRIST_ANGLE_STRAIGHT);
                    turnArm(ConstantValues.OUTTAKE_SPECIMEN);
                    claw.turnToAngle(ConstantValues.CLAW_SPECIMEN);
                } else if (gamepad2.options) {
                    targetPos = ConstantValues.SECOND_SPECIMIN_POS;
                    wrist.turnToAngle(ConstantValues.WRIST_ANGLE_SPECIMEN);
                    turnArm(ConstantValues.OUTTAKE_SPECIMEN);
                    //claw.turnToAngle(ConstantValues.CLAW_SPECIMEN);
                } else if (gamepad2.left_bumper) {
                        targetPos = ConstantValues.HIGH_BASKET_POS;
                        wrist.turnToAngle(ConstantValues.WRIST_ANGLE_DEPOSIT);
                        turnArm(ConstantValues.OUTTAKE_HIGH_BASKET);
                }
                break;

            case OUTTAKE_DOWN:
                if (timer.seconds() > ConstantValues.TIME_CLAW_CLOSE) {
                    wrist.turnToAngle(ConstantValues.WRIST_ANGLE_INIT);
                    turnArm(ConstantValues.OUTTAKE_ANGLE_INIT);
                    timer.reset();
                    currState = RobotState.SLIDES_DOWN;
                }
                break;

            case SLIDES_DOWN:
                if (timer.seconds() >= ConstantValues.TIME_OUTTAKE_FOLD) {
                    targetPos = ConstantValues.BOTTOM_POS;
                    claw.turnToAngle(ConstantValues.CLAW_OPEN);
                    currState = RobotState.DRIVING;
                }
                break;

        }

        checkForSample();

        telemetry.update();
    }

    public void turnArm(int angle) {
        leftArm.turnToAngle(angle);
        rightArm.turnToAngle(angle);
    }

    public void moveSlides() {
        currentPos = (topSlide.getCurrentPosition() + bottomSlide.getCurrentPosition()) / 2.0;
        if (Math.abs(currentPos - targetPos) > 5) {
            currentBatteryVoltage = batteryVoltage.getVoltage();
            double voltageScale = ConstantValues.BASE_BATTERY_POWER / currentBatteryVoltage;
            powerOutput = slidePID.calculate(currentPos, targetPos);
            powerOutput = Math.max(-1, Math.min(1, powerOutput));
            topSlide.setPower(powerOutput * voltageScale);
            bottomSlide.setPower(powerOutput * voltageScale);
        }
    }

    public void checkForSample() {
        if (colorRangeSensor.getDistance(DistanceUnit.CM) <= ConstantValues.COLOR_SENSOR_DISTANCE) {
            int[] sampleRGB = {colorRangeSensor.red(), colorRangeSensor.green(), colorRangeSensor.blue()};
            // Color detection of sample
            if (sampleRGB[0] > ConstantValues.COLOR_RED_THRESHOLD && sampleRGB[1] > ConstantValues.COLOR_HIGH_BLUE_THRESHOLD) {
                sampleColor = SampleColor.YELLOW;
                gamepad1.setLedColor(200, 150, 0, -1);
            } else if (sampleRGB[0] > ConstantValues.COLOR_RED_THRESHOLD && sampleRGB[1] < ConstantValues.COLOR_HIGH_BLUE_THRESHOLD) {
                sampleColor = SampleColor.RED;
                gamepad1.setLedColor(150, 0, 0, -1);
            } else if (sampleRGB[1] > ConstantValues.COLOR_LOW_BLUE_THRESHOLD) {
                sampleColor = SampleColor.BLUE;
                gamepad1.setLedColor(0, 0, 150, -1);
            }
        } else {
            sampleColor = SampleColor.NONE;
            gamepad1.setLedColor(255, 255, 255, -1);
        }
    }

    public void updateActions(TelemetryPacket packet) {

        List<Action> newActions = new ArrayList<>();
        for (Action action : runningActions) {
            action.preview(packet.fieldOverlay());
            if (action.run(packet))
                newActions.add(action);
        }
        runningActions = newActions;
        dash.sendTelemetryPacket(packet);
    }

    public float[] getRobotPos() {
        float[] robotPos = new float[3];

        try {
            SharedPreferences prefs = hardwareMap.appContext.getSharedPreferences("Robot_Pos", 0);
            robotPos[0] = prefs.getFloat("x", 0);
            robotPos[1] = prefs.getFloat("y", 0);
            robotPos[2] = prefs.getFloat("heading", 0);

        } catch (Exception e) {
            telemetry.addData("Error", "Falied to get heading");
            telemetry.update();
        }

        return robotPos;
    }

    public void getSpecimenLocations() {
        double currentDistance = distance.getDistance(DistanceUnit.INCH);

        // Add the current measurement to the queue
        if (distanceTimer.milliseconds() > 50) {
            distanceMeasurements.add(currentDistance);
            distanceTimer.reset();
        }

        // Remove the oldest measurement if the queue exceeds the limit
        if (distanceMeasurements.size() > 5) {
            distanceMeasurements.poll();
        }

        // Calculate the average distance
        averageDistance = calculateAverage(distanceMeasurements);

        // Get real-world sample locations from the camera
        List<double[]> detectedSamples = camera.getRealWorldSampleLocations(
                averageDistance,
                Math.toRadians(90) - Math.abs(drive.pose.heading.toDouble())
        );

        // Process detected samples
        for (double[] coords : detectedSamples) {
            telemetry.addLine(String.format("Sample at (%f, %f)", coords[0], coords[2]));
        }

        if (!detectedSamples.isEmpty()) {
            double[] closestSample = detectedSamples.get(0);
            xDistanceToSpecimen = closestSample[0]; // Save x-distance
        } else {
            xDistanceToSpecimen = 0; // No specimen detected, reset to 0
        }
    }
    private double calculateAverage(Queue<Double> measurements) {
        double sum = 0;
        for (double measurement : measurements) {
            sum += measurement;
        }
        return measurements.isEmpty() ? 0 : sum / measurements.size();
    }

}
