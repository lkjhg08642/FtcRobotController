package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp (name = "calibration")
public class testingCode extends LinearOpMode {
    Servo ramp;
    Servo rightArm;
    Servo leftArm;
    CRServo intaker;
    Servo intakeControl;
    Servo magnetLifter;
    Servo launcher;

    DcMotorEx topLeft;
    DcMotorEx bottomLeft;
    DcMotorEx topRight;
    DcMotorEx bottomRight;
    DcMotorEx leftSlide;
    DcMotorEx rightSlide;
    DcMotorEx winch;

    @Override
    public void runOpMode() throws InterruptedException {
        winch = hardwareMap.get(DcMotorEx.class, "winch");
        winch.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        winch.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        magnetLifter = hardwareMap.servo.get("magnetLifter");
        launcher = hardwareMap.servo.get("launcher");
        magnetLifter.setDirection(Servo.Direction.REVERSE);
        launcher.setDirection(Servo.Direction.REVERSE);

        intaker = hardwareMap.crservo.get("intaker");
        intakeControl = hardwareMap.servo.get("intakeControl");

        intakeControl.setPosition(0);

        magnetLifter.setPosition(0);
        launcher.setPosition(0.05);

        winch.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        waitForStart();

        while (opModeIsActive()) {
            telemetry.addData("magnetPos", magnetLifter.getPosition());
            telemetry.addData("intakeControlPos", intakeControl.getPosition());
            telemetry.addData("winchHeight", winch.getCurrentPosition());
            if (gamepad1.dpad_down)
                magnetLifter.setPosition(magnetLifter.getPosition() - 0.001);
            else if (gamepad1.dpad_up)
                magnetLifter.setPosition(magnetLifter.getPosition() + 0.001);

            if (gamepad1.x)
                magnetLifter.setPosition(0.17);
            else if (gamepad1.y)
                magnetLifter.setPosition(0);

            if (gamepad1.a)
                intakeControl.setPosition(intakeControl.getPosition() - 0.001);
                //launcher.setPosition(launcher.getPosition() - 0.001);
            else if (gamepad1.b)
                intakeControl.setPosition(intakeControl.getPosition() + 0.001);
                //launcher.setPosition(launcher.getPosition() + 0.001);

            if (gamepad1.dpad_left)
                launcher.setPosition(0);
            else if (gamepad1.dpad_right)
                launcher.setPosition(0.2);

            intaker.setPower(gamepad1.right_stick_y);
//            if (winch.getCurrentPosition() >= -10 && winch.getCurrentPosition() <= 1000) {
//                winch.setPower(-gamepad1.left_stick_y);
//            }
            winch.setPower(-gamepad1.left_stick_y);

            telemetry.update();
        }
    }
}
