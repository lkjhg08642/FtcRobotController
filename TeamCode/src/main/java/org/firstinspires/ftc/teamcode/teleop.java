package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;


@TeleOp(name = "teleop")
public class teleop extends OpMode {

    SimpleServo intakeAngle;
    SimpleServo claw;
    SimpleServo intakeExtension;
    SimpleServo leftArm;
    SimpleServo rightArm;

    DcMotor intakeMotor;
    double angle = 1;
    ElapsedTime timer = new ElapsedTime();

    public enum RobotState {
        DRIVING,
        INTAKE_OUT_UP,
        INTAKE_OUT_DOWN,
        ARMS_UP_CLAW_OPEN,
        ARMS_DOWN_CLAW_OPEN,
        ARMS_DOWN_CLAW_CLOSED,
        ARMS_OUT_CLAW_CLOSED,
        ARMS_OUT_CLAW_OPEN
    }

    RobotState currState = RobotState.DRIVING;

    @Override
    public void init() {

        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");

        intakeAngle = new SimpleServo(hardwareMap, "intakeAngle", 0, 355);
        claw = new SimpleServo(hardwareMap, "claw", 0, 100);
        intakeExtension = new SimpleServo(hardwareMap, "intakeExtension", 20, 355);
        leftArm = new SimpleServo(hardwareMap, "leftArm", 0, 355);
        rightArm = new SimpleServo(hardwareMap, "rightArm", 0, 355);

        intakeAngle.setInverted(true);
        intakeAngle.turnToAngle(ActuatorValues.INTAKE_ANGLE_UP);
        claw.setInverted(true);
        claw.setPosition(0);
        intakeExtension.setInverted(true);
        //intakeExtension.setPosition(ActuatorValues.EXTENDED_ANGLE_INIT);
        //leftArm.setInverted(true);
        leftArm.setPosition(0);
        rightArm.setInverted(true);
        rightArm.setPosition(0);

        timer.reset();
    }

    @Override
    public void loop() {
        intakeMotor.setPower(gamepad2.right_stick_y * 0.65);
        if (gamepad1.dpad_up){
            leftArm.rotateByAngle(2);
            rightArm.rotateByAngle(2);
        }
        if (gamepad1.dpad_down){
            leftArm.rotateByAngle(-2);
            rightArm.rotateByAngle(-2);
        }
        telemetry.addData("intake power:", intakeMotor.getPower());
        telemetry.addData("Current State:", currState);
        telemetry.addData("Timer:", timer.seconds());
        telemetry.addData("arm angle:", leftArm.getAngle());

//        switch (currState) {
//            case DRIVING:
//                //default driving states
//                intakeAngle.turnToAngle(ActuatorValues.INTAKE_ANGLE_UP);
//                intakeExtension.turnToAngle(ActuatorValues.EXTENDED_ANGLE_INIT);
//
//                if (gamepad2.dpad_down) {
//                    intakeExtension.turnToAngle(ActuatorValues.EXTENDED_ANGLE);
//                    timer.reset();
//                    currState = RobotState.INTAKE_OUT_DOWN;
//                }
//                break;
//            //other controls here too
//
//            case INTAKE_OUT_UP:
//                intakeExtension.turnToAngle(ActuatorValues.EXTENDED_ANGLE_INIT);
//                currState = RobotState.DRIVING;
//                break;
//
//            case INTAKE_OUT_DOWN:
//                if (timer.seconds() >= ActuatorValues.TIME_INTAKE_OUT) {
//                    intakeAngle.turnToAngle(ActuatorValues.INTAKE_ANGLE_DOWN);
//                }
//                if (!gamepad2.dpad_down) {
//                    intakeAngle.turnToAngle(ActuatorValues.INTAKE_ANGLE_UP);
//                    currState = RobotState.INTAKE_OUT_UP;
//                }
//                break;
//
//            case ARMS_DOWN_CLAW_OPEN:
//                claw.turnToAngle(ActuatorValues.CLAW_CLOSED);
//                currState = RobotState.ARMS_DOWN_CLAW_CLOSED;
//                break;
//
//            case ARMS_DOWN_CLAW_CLOSED:
//                if (claw.getAngle() == ActuatorValues.CLAW_CLOSED) {
//                    currState = RobotState.ARMS_OUT_CLAW_CLOSED;
//                }
//                break;
//            case ARMS_OUT_CLAW_CLOSED:
//                //TODO: ADD slides and arm logic
//                currState = RobotState.ARMS_OUT_CLAW_OPEN;
//                break;
//            case ARMS_OUT_CLAW_OPEN:
//                //TODO: Add different levels of blocks
//                if (gamepad2.right_bumper) {
//                    claw.turnToAngle(ActuatorValues.CLAW_OPEN);
//                    //Add turn wrist
//                    currState = RobotState.ARMS_DOWN_CLAW_OPEN;
//                    break;
//                }
//
//        }
        telemetry.update();
        //338.67
    }

}