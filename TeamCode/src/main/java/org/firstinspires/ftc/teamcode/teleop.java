package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.MecanumDrive.PARAMS;

import com.acmerobotics.roadrunner.ftc.LazyImu;
import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

//TODO: 1.Finish Implementing the different states (remember to time wrist and arm togeether) 2.Add manual controls that are only active in a certain state
@TeleOp(name = "teleop")
public class teleop extends OpMode {

    ColorRangeSensor colorRangeSensor;
    VoltageSensor batteryVoltage;
    LazyImu imu;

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

    double mult = 1;

    ElapsedTime timer = new ElapsedTime();
    ElapsedTime loopTime = new ElapsedTime();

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
        imu = new LazyImu(hardwareMap, "imu", new RevHubOrientationOnRobot(
                PARAMS.logoFacingDirection, PARAMS.usbFacingDirection));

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
//        telemetry.addData("Slide Power:", powerOutput);
//        telemetry.addData("Current State:", currState);
//        telemetry.addData("Loop Time:", loopTime.milliseconds());
        telemetry.addData("robot angle:", imu.get().getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
        telemetry.addData("SAMPLE COLOR:", sampleColor);
        telemetry.addData("Sample Distance:", colorRangeSensor.getDistance(DistanceUnit.CM));
        telemetry.addData("slide position:", topSlide.getCurrentPosition());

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

}
