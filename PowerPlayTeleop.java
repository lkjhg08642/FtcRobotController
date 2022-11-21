package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name="wow teleop")
public class pp_teleop extends OpMode {
    public enum LiftState{
        LIFT_GRIPPER,
        LIFT_SLIDES,
        LIFT_SLIDES_ML,
        LIFT_ORMS,
        LIFT_ORMS_MIDDLE,
        LIFT_ORMS_LOW,
        LIFT_RELEASE,
        LIFT_ORMSDN,
        LIFT_SLIDESDN
    }
    LiftState liftState = LiftState.LIFT_GRIPPER;

    //Declaring Variables
    double sliderPosUp = 0.475;
    double sliderPosDn = 0.05;
    double armPosUp = 0.55;
    double armPosDn = 0.025;

    double gripTime = 0.6;
    double liftTime = 0.45;
    double releaseTime = 0.4;
    double ormDnTime = 0.55;
    double lift = 1;

    ElapsedTime gripperTimer = new ElapsedTime();
    ElapsedTime slidesTimer = new ElapsedTime();
    ElapsedTime releaseTimer = new ElapsedTime();
    ElapsedTime ormDnTimer = new ElapsedTime();

    CRServo leftIntake;
    CRServo rightIntake;
    Servo leftArm;
    Servo rightArm;
    Servo sliderLeft;
    Servo sliderRight;
    Servo gripper;

    DcMotor topLeft;
    DcMotor bottomLeft;
    DcMotor topRight;
    DcMotor bottomRight;

    public void init() {
        gripperTimer.reset();
        slidesTimer.reset();
        releaseTimer.reset();
        ormDnTimer.reset();

        //Configuring Motors
        topLeft = hardwareMap.dcMotor.get("topLeft");
        bottomLeft = hardwareMap.dcMotor.get("bottomLeft");
        topRight = hardwareMap.dcMotor.get("topRight");
        bottomRight = hardwareMap.dcMotor.get("bottomRight");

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
        switch (liftState) {
            case LIFT_GRIPPER:
                // Waiting for some input
                //Low Junction
                if (gamepad2.left_bumper && gamepad2.dpad_up){
                    lift = 2;
                    gripper.setPosition(0.3);
                    gripperTimer.reset();
                    liftState = LiftState.LIFT_SLIDES_ML;
                }
                //Medium Junction
                else if (gamepad2.right_bumper && gamepad2.dpad_up){
                    lift = 1;
                    gripper.setPosition(0.3);
                    gripperTimer.reset();
                    liftState = LiftState.LIFT_SLIDES_ML;
                }
                //High Junction
                else if (gamepad2.dpad_up){
                    lift = 3;
                    gripper.setPosition(0.3);
                    gripperTimer.reset();
                    liftState = LiftState.LIFT_SLIDES;
                }
                break;
            case LIFT_SLIDES:
                //Lift to High Junction
                if (gripperTimer.seconds() >= gripTime){
                    sliderLeft.setPosition(1 - sliderPosUp);
                    sliderRight.setPosition(sliderPosUp);
                    slidesTimer.reset();
                    liftState = LiftState.LIFT_ORMS;
                }
                break;
            case LIFT_SLIDES_ML:
                //Lift to Medium or Low Junction
                if (gripperTimer.seconds() >= gripTime) {
                    sliderLeft.setPosition(0.55);
                    sliderRight.setPosition(0.45);
                    if (lift == 1){
                        slidesTimer.reset();
                        liftState = LiftState.LIFT_ORMS_LOW;
                    }else{
                        slidesTimer.reset();
                        liftState = LiftState.LIFT_ORMS_MIDDLE;
                    }
                }
                break;
            case LIFT_ORMS_MIDDLE:
                //Arms to Medium Junction
                if (slidesTimer.seconds() >= 0.3) {
                    leftArm.setPosition(0.715);
                    rightArm.setPosition(0.715);
                    liftState = LiftState.LIFT_RELEASE;
                }
                break;
            case LIFT_ORMS_LOW:
                //Arms to Low Junction
                if (slidesTimer.seconds() >= 0.3){
                    leftArm.setPosition(0.8);
                    rightArm.setPosition(0.8);
                    liftState = LiftState.LIFT_RELEASE;
                }
                break;
            case LIFT_ORMS:
                //Arms to High Junction
                if (slidesTimer.seconds() >= liftTime) {
                    leftArm.setPosition(armPosUp);
                    rightArm.setPosition(armPosUp);
                    liftState = LiftState.LIFT_RELEASE;
                }
                break;
            case LIFT_RELEASE:
                //Release Cone
                if(gamepad2.dpad_down){
                    gripper.setPosition(0);
                    releaseTimer.reset();
                    liftState = LiftState.LIFT_ORMSDN;
                }
                break;
            case LIFT_ORMSDN:
                //Arms down
                if (releaseTimer.seconds() >= releaseTime){
                    leftArm.setPosition(armPosDn);
                    rightArm.setPosition(armPosDn);
                    ormDnTimer.reset();
                    liftState = LiftState.LIFT_SLIDESDN;
                }
                break;
            case LIFT_SLIDESDN:
                //Slides down
                if (lift == 3){
                    if (ormDnTimer.seconds() >= ormDnTime){
                        sliderLeft.setPosition(1 - sliderPosDn);
                        sliderRight.setPosition(sliderPosDn);
                        liftState = LiftState.LIFT_GRIPPER;
                    }
                }else{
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
        // small optimization, instead of repeating ourselves in each
        // lift state case besides LIFT_START for the cancel action,
        // it's just handled here
        if (gamepad1.y && liftState != LiftState.LIFT_GRIPPER) {
            liftState = LiftState.LIFT_GRIPPER;
        }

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

        if (gamepad2.a){
            leftIntake.setPower(1);
            rightIntake.setPower(-1);
        }else if (gamepad2.b){
            leftIntake.setPower(-1);
            rightIntake.setPower(1);
        }else{
            leftIntake.setPower(-gamepad2.right_stick_y);
            rightIntake.setPower(gamepad2.right_stick_y);
        }
    }
}
