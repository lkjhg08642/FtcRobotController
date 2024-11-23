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
        ARMS_DOWN_CLAW_OPEN,
        ARMS_DOWN_CLAW_CLOSED,
        ARMS_OUT_CLAW_CLOSED,
        DEPOSIT,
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
        intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_UP);
        claw.setInverted(true);
        claw.setPosition(0);
        intakeExtension.setInverted(true);

        leftArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT);
        rightArm.setPosition(ConstantValues.OUTTAKE_ANGLE_INIT);

        timer.reset();
    }

    @Override
    public void loop() {
        intakeMotor.setPower(gamepad2.right_stick_y * 0.65);

        telemetry.addData("intake power:", intakeMotor.getPower());
        telemetry.addData("Current State:", currState);
        telemetry.addData("Timer:", timer.seconds());
        telemetry.addData("arm angle:", leftArm.getAngle());

        switch (currState) {
            case DRIVING:
                //default driving states
                intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_UP);
                intakeExtension.turnToAngle(ConstantValues.EXTENDED_ANGLE_INIT);

                if (gamepad2.dpad_down) {
                    intakeExtension.turnToAngle(ConstantValues.EXTENDED_ANGLE);
                    timer.reset();
                    currState = RobotState.INTAKE_OUT_DOWN;
                }
                break;
            //other controls here too

            case INTAKE_OUT_UP:
                intakeExtension.turnToAngle(ConstantValues.EXTENDED_ANGLE_INIT);
                currState = RobotState.DRIVING;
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

            case ARMS_DOWN_CLAW_OPEN:
                claw.turnToAngle(ConstantValues.CLAW_CLOSED);
                timer.reset();
                currState = RobotState.ARMS_DOWN_CLAW_CLOSED;
                break;

            case ARMS_DOWN_CLAW_CLOSED:
                //TODO: ADD slides and arm logic
                if (timer.seconds() >= ConstantValues.TIME_CLAW_CLOSE)
                    //run slides
                    timer.reset();
                    currState = RobotState.ARMS_OUT_CLAW_CLOSED;
                break;

            case ARMS_OUT_CLAW_CLOSED:
                turnArm(100);
                currState = RobotState.DEPOSIT;
                break;

            case DEPOSIT:
                break;

        }
        telemetry.update();
        //338.67
    }

    public void turnArm(int angle) {
        leftArm.turnToAngle(angle);
        rightArm.turnToAngle(angle);
    }

}