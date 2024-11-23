package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.robot.Robot;
import com.qualcomm.robotcore.util.ElapsedTime;


@TeleOp(name = "teleop")
public class teleop extends OpMode {

    SimpleServo intakeAngle;
    SimpleServo claw;
    SimpleServo intakeExtension;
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

        intakeAngle.setInverted(true);
        intakeAngle.turnToAngle(ActuatorValues.INTAKE_ANGLE);
        claw.setInverted(true);
        claw.setPosition(0);
        intakeExtension.setInverted(true);
        intakeExtension.setPosition(ActuatorValues.EXTENDED_ANGLE_INIT);

        timer.reset();
    }

    @Override
    public void loop() {
        intakeMotor.setPower(gamepad1.right_stick_y*0.65);
        if (gamepad1.dpad_up){

            angle += 0.001;
        }
        if (gamepad1.dpad_down){
            angle -= 0.001;
        }
        //intakeExtension.setPosition(angle);
        telemetry.addData("intake power:", intakeMotor.getPower());
        telemetry.addData("intake angle:", intakeExtension.getAngle());
        telemetry.update();

        switch (currState) {
            case DRIVING:
                //default driving states
                intakeAngle.turnToAngle(ActuatorValues.INTAKE_ANGLE_INIT);
                intakeExtension.turnToAngle(ActuatorValues.EXTENDED_ANGLE_INIT);
                if (gamepad1.dpad_up){
                    currState = RobotState.INTAKE_OUT_UP;
                }else if (gamepad1.dpad_down){
                    currState = RobotState.INTAKE_OUT_UP
                }
                //other controls here too
                break;
            case INTAKE_OUT_UP:
                intakeAngle.turnToAngle(ActuatorValues.INTAKE_ANGLE_INIT);
                intakeExtension.turnToAngle(ActuatorValues.EXTENDED_ANGLE);
                timer.reset();
                currState = RobotState.INTAKE_OUT_DOWN;
                break;
            case INTAKE_OUT_DOWN:
                if (timer.seconds() >= ActuatorValues.TIME_INTAKE_OUT) {
                    intakeAngle.turnToAngle(ActuatorValues.INTAKE_ANGLE);
                    intakeExtension.turnToAngle(ActuatorValues.EXTENDED_ANGLE);
                    currState = RobotState.DRIVING;
                }
                break;

        }
        //338.67
    }

}