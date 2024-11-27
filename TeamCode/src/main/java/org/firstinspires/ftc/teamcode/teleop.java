package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.ftc.FeedforwardFactory;
import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

//TODO: 1.Finish Implementing the different states (remember to time wrist and arm togeether) 2.Add manual controls that are only active in a certain state
@TeleOp(name = "teleop")
public class teleop extends OpMode {

    SimpleServo intakeAngle;
    SimpleServo claw;
    SimpleServo intakeExtension;
    SimpleServo leftArm;
    SimpleServo rightArm;
    SimpleServo wrist;

    DcMotorEx bottomLeft;
    DcMotorEx bottomRight;
    DcMotorEx topLeft;
    DcMotorEx topRight;
    DcMotorEx[] motors;

    DcMotorEx intakeMotor;
    DcMotorEx bottomSlide;
    DcMotorEx topSlide;

    ElapsedTime timer = new ElapsedTime();

    PIDController slidePID = new PIDController(ConstantValues.P, ConstantValues.I, ConstantValues.D);

    int targetPos = 0;
    double currentPos;
    double powerOutput;
    boolean isHigh = false;

    public enum RobotState {
        DRIVING,
        INTAKE_OUT_UP,
        INTAKE_OUT_DOWN,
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

        bottomLeft = hardwareMap.get(DcMotorEx.class, "bottomLeft");
        topLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        bottomRight = hardwareMap.get(DcMotorEx.class, "bottomRight");
        topRight = hardwareMap.get(DcMotorEx.class, "frontRight");

        motors = new DcMotorEx[]{bottomLeft, topLeft, bottomRight, topRight};

        for (int i = 0; i < motors.length; i++)
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        bottomSlide = hardwareMap.get(DcMotorEx.class, "bottomSlideMotor");
        topSlide = hardwareMap.get(DcMotorEx.class, "topSlideMotor");

        topSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        bottomSlide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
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

        intakeAngle.setInverted(true);
        intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_UP);
        claw.setInverted(true);
        claw.setPosition(ConstantValues.CLAW_OPEN);
        intakeExtension.setInverted(true);
        intakeExtension.turnToAngle(ConstantValues.EXTENDED_ANGLE_INIT);

        leftArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT);
        rightArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT);

        wrist.setInverted(true);
        wrist.turnToAngle(ConstantValues.WRIST_ANGLE_INIT);

        timer.reset();
    }

    @Override
    public void loop() {
        telemetry.addData("intake power:", intakeMotor.getPower());
        telemetry.addData("Current State:", currState);
        telemetry.addData("Timer:", timer.seconds());
        telemetry.addData("arm angle:", leftArm.getAngle());

        moveSlides();

        intakeMotor.setPower(gamepad2.right_stick_y * 0.65);

        switch (currState) {
            case DRIVING:
                //default driving states
                intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_UP);
                intakeExtension.turnToAngle(ConstantValues.EXTENDED_ANGLE_INIT);
                if (gamepad2.dpad_down) {
                    intakeExtension.turnToAngle(ConstantValues.EXTENDED_ANGLE);
                    timer.reset();
                    currState = RobotState.INTAKE_OUT_DOWN;
                } else if (gamepad2.left_bumper) {
                    isHigh = true;
                    currState = RobotState.ARMS_DOWN_CLAW_OPEN;
                } else if (gamepad2.right_bumper){
                    isHigh = false;
                    currState = RobotState.ARMS_DOWN_CLAW_OPEN;
                }
                break;

            case INTAKE_OUT_DOWN:
                if (timer.seconds() >= ConstantValues.TIME_INTAKE_OUT) {
                    intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_DOWN);
                }
                if (!gamepad2.dpad_down) {
                    intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_UP);
                    currState = RobotState.INTAKE_OUT_UP;
                }
                break;

            case INTAKE_OUT_UP:
                intakeExtension.turnToAngle(ConstantValues.EXTENDED_ANGLE_INIT);
                currState = RobotState.DRIVING;
                break;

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
                        targetPos = ConstantValues.LOW_BASKET_POS;
                    timer.reset();
                    currState = RobotState.ARMS_OUT_CLAW_CLOSED;
                }
                break;

            case ARMS_OUT_CLAW_CLOSED:
                if (currentPos >= ConstantValues.ARM_SLIDE_HEIGHT_THRESHOLD) {
                    turnArm(ConstantValues.OUTTAKE_HIGH_BASKET);
                    wrist.turnToAngle(ConstantValues.WRIST_ANGLE_STRAIGHT);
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

                if (gamepad2.touchpad) {
                    targetPos = ConstantValues.BOTTOM_POS;
                } else if (gamepad2.share) {
                    targetPos = ConstantValues.HIGH_BASKET_POS;
                } else if (gamepad2.options) {
                    targetPos = ConstantValues.LOW_BASKET_POS;
                }
                break;

            case OUTTAKE_DOWN:
                if (timer.seconds() > ConstantValues.TIME_CLAW_CLOSE) {
                    turnArm(ConstantValues.OUTTAKE_ANGLE_INIT);
                    wrist.turnToAngle(ConstantValues.WRIST_ANGLE_INIT);
                    timer.reset();
                    currState = RobotState.SLIDES_DOWN;
                }
                break;

            case SLIDES_DOWN:
                if (timer.seconds() >= ConstantValues.TIME_OUTTAKE_FOLD) {
                    targetPos = ConstantValues.BOTTOM_POS;
                    currState = RobotState.DRIVING;
                }
                break;

        }

        if (gamepad1.left_bumper) {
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

        telemetry.update();
    }

    public void turnArm(int angle) {
        leftArm.turnToAngle(angle);
        rightArm.turnToAngle(angle);
    }

    public void moveSlides() {
        currentPos = topSlide.getCurrentPosition();
        powerOutput = slidePID.calculate(currentPos, targetPos);
        powerOutput = Math.max(-1, Math.min(1, powerOutput));
        topSlide.setPower(powerOutput);
        bottomSlide.setPower(powerOutput);
    }

}