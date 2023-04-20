package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name="child")
public class child extends OpMode {
    //Setting Lift States
    public enum LiftState{
        LIFT_GRIPPER,
        LIFT_SLIDES,
        LIFT_ORMS,
        STACK,
        LIFT_RELEASE,
        LIFT_ORMSDN,
        LIFT_SLIDESDN
    }
    LiftState liftState = LiftState.LIFT_GRIPPER;

    //Declaring Variables
    double sliderPosUp = 0.475;
    double sliderMedPosUp = 0.33;
    double sliderPosDn = 0.05;

    double armPosUp = 0.5+0.005;
    double armPosMedUp = 0.6425+0.005;
    double armLowPosUp = 0.76+0.005;
    double armPosDn = 0.051;
    double armCyclePosUp = 0.8+0.005;
    double armCyclePosDn = 0.84+0.005;
    double gripOpen = 0.15;

    double gripTime = 0.6;
    double liftTime = 0.45;
    double releaseTime = 0.4;
    double ormDnTime = 0.75;
    double lift = 1;
    double stack = 0;
    boolean stackCones = false;


    ElapsedTime gripperTimer = new ElapsedTime();
    ElapsedTime slidesTimer = new ElapsedTime();
    ElapsedTime releaseTimer = new ElapsedTime();
    ElapsedTime ormDnTimer = new ElapsedTime();

    //Declaring Servos and Motors
    CRServo leftIntake;
    CRServo rightIntake;
    Servo leftArm;
    Servo rightArm;
    Servo sliderLeft;
    Servo sliderRight;
    Servo gripper;

    DcMotorEx topLeft;
    DcMotorEx bottomLeft;
    DcMotorEx topRight;
    DcMotorEx bottomRight;

    public void init() {
        gripperTimer.reset();
        slidesTimer.reset();
        releaseTimer.reset();
        ormDnTimer.reset();

        //Configuring Motors
        topLeft = hardwareMap.get(DcMotorEx.class,"topLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class,"bottomLeft");
        topRight = hardwareMap.get(DcMotorEx.class,"topRight");
        bottomRight = hardwareMap.get(DcMotorEx.class,"bottomRight");

        topRight.setDirection(DcMotor.Direction.REVERSE);
        bottomRight.setDirection(DcMotor.Direction.REVERSE);

        DcMotor[] allMotors;
        allMotors = new DcMotor[]{topLeft, topRight, bottomRight, bottomLeft};
        for (DcMotor motor : allMotors){
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        //Configuring Servos
        leftIntake = hardwareMap.crservo.get("leftIntake");
        rightIntake = hardwareMap.crservo.get("rightIntake");
        leftArm = hardwareMap.servo.get("leftOrm");
        rightArm = hardwareMap.servo.get("rightOrm");
        sliderLeft = hardwareMap.servo.get("sliderLeft");
        sliderRight = hardwareMap.servo.get("sliderRight");
        gripper = hardwareMap.servo.get("gripper");
        rightArm.setDirection(Servo.Direction.REVERSE);

        //Init Servo Position
        sliderLeft.setPosition(1 - sliderPosDn);
        sliderRight.setPosition(sliderPosDn);
        leftArm.setPosition(armPosDn);
        rightArm.setPosition(armPosDn);
        gripper.setPosition(0);
    }

    public void loop() {
        telemetry.addData("Lift State",liftState);
        telemetry.addData("StackCones", stackCones);
        //Automated Outtaking
        switch (liftState) {
            case LIFT_GRIPPER:
                telemetry.update();
                // Waiting for some input
                if (gamepad2.dpad_up){
                    //Deciding for High,Middle or Low Junction
                    //High
                    lift = 3;
                    gripper.setPosition(0.295);
                    gripperTimer.reset();
                    liftState = LiftState.LIFT_SLIDES;
                } else if (gamepad2.left_bumper){
                    //Low
                    lift = 2;
                    gripper.setPosition(0.295);
                    gripperTimer.reset();
                    liftState = LiftState.LIFT_SLIDES;
                } else if (gamepad2.right_bumper){
                    //Low
                    lift = 1;
                    gripper.setPosition(0.295);
                    gripperTimer.reset();
                    liftState = LiftState.LIFT_SLIDES;
                }
                break;
            case LIFT_SLIDES:
                telemetry.update();
                if (gripperTimer.seconds() >= gripTime){
                    if (lift ==3){
                        sliderLeft.setPosition(1 - sliderPosUp);
                        sliderRight.setPosition(sliderPosUp);
                        slidesTimer.reset();
                        liftState = LiftState.LIFT_ORMS;
                    }else{
                        sliderLeft.setPosition(1 - sliderMedPosUp);
                        sliderRight.setPosition(sliderMedPosUp);
                        slidesTimer.reset();
                        liftState = LiftState.LIFT_ORMS;
                    }
                }
                break;
            case LIFT_ORMS:
                telemetry.update();
                if (slidesTimer.seconds() >= liftTime) {
                    if (lift == 3) {
                        leftArm.setPosition(armPosUp);
                        rightArm.setPosition(armPosUp);
                        liftState = LiftState.LIFT_RELEASE;
                    }
                    else if (lift == 2) {
                        leftArm.setPosition(armPosMedUp);
                        rightArm.setPosition(armPosMedUp);
                        liftState = LiftState.LIFT_RELEASE;
                    }
                    else if (lift == 1) {
                        leftArm.setPosition(armLowPosUp);
                        rightArm.setPosition(armLowPosUp);
                        liftState = LiftState.LIFT_RELEASE;
                    }
                }
                break;
            case LIFT_RELEASE:
                telemetry.update();
                if (gamepad2.dpad_down) {
                    gripper.setPosition(0);
                    releaseTimer.reset();
                    stackCones = false;
                    liftState = LiftState.LIFT_ORMSDN;
                }
                break;
            case LIFT_ORMSDN:
                telemetry.update();
                if (releaseTimer.seconds() >= releaseTime){
                    if(!stackCones){
                        sliderLeft.setPosition(1 - sliderPosUp);
                        sliderRight.setPosition(sliderPosUp);
                        leftArm.setPosition(armPosDn);
                        rightArm.setPosition(armPosDn);
                        ormDnTimer.reset();
                        liftState = LiftState.LIFT_SLIDESDN;
                    }
                }
                break;
            case LIFT_SLIDESDN:
                telemetry.update();
                if (lift == 3){
                    if (ormDnTimer.seconds() >= ormDnTime){
                        sliderLeft.setPosition(1 - sliderPosDn);
                        sliderRight.setPosition(sliderPosDn);
                        liftState = LiftState.LIFT_GRIPPER;
                    }
                }
                else{
                    if (ormDnTimer.seconds() >= 1){
                        sliderLeft.setPosition(1 - sliderPosDn);
                        sliderRight.setPosition(sliderPosDn);
                        liftState = LiftState.LIFT_GRIPPER;
                    }
                }
                break;
            default:
                // should never be reached, as liftState should never be null
                liftState = LiftState.LIFT_GRIPPER;
        }

        //Driver Controls
        if (gamepad1.right_bumper) {
            //Fast Mode
            topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x));
            topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x));
            bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x));
            bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x));
        } else if (gamepad1.left_bumper) {
            //Micro Controls
            topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.2);
            topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.2);
            bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.2);
            bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.2);
        } else {
            //Regular Speed
            topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.6);
            topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.6);
            bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.6);
            bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.6);
        }
        //Intaking Controls
        leftIntake.setPower(-gamepad2.right_stick_y);
        rightIntake.setPower(gamepad2.right_stick_y);
    }

    public void move(int moveVal, int power){
        topLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        topLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        topRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        topRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bottomLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        bottomLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bottomRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        bottomRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        topLeft.setTargetPosition(topLeft.getCurrentPosition() + moveVal);
        topRight.setTargetPosition(topRight.getCurrentPosition() + moveVal);
        bottomLeft.setTargetPosition(bottomLeft.getCurrentPosition() + moveVal);
        bottomRight.setTargetPosition(bottomLeft.getCurrentPosition() + moveVal);

        topLeft.setVelocity(power);
        topRight.setVelocity(power);
        bottomLeft.setVelocity(power);
        bottomRight.setVelocity(power);

        topLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        topRight.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        bottomLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        bottomRight.setMode(DcMotor.RunMode.RUN_TO_POSITION);
    }
    public void resetMotorBehavior(){
        topLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        topRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bottomLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bottomRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
}