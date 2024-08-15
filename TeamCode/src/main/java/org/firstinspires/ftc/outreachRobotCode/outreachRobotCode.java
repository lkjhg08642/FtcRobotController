package org.firstinspires.ftc.outreachRobotCode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
@TeleOp(name="outreach control thingy")
public class outreachRobotCode extends LinearOpMode {
    DcMotor topLeftMotor;
    DcMotor bottomLeftMotor;
    DcMotor topRightMotor;
    DcMotor bottomRightMotor;
    DcMotor extender;
    Servo arm;
    double hap = 0.97;
    double lap = 0.9;
    public void runOpMode() {

        topLeftMotor = hardwareMap.dcMotor.get("topLeft");
        bottomLeftMotor = hardwareMap.dcMotor.get("bottomLeft");
        topRightMotor = hardwareMap.dcMotor.get("topRight");
        bottomRightMotor = hardwareMap.dcMotor.get("bottomRight");

        topLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        bottomLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        extender = hardwareMap.dcMotor.get("slide");

        arm = hardwareMap.servo.get("arm");
        arm.setDirection(Servo.Direction.REVERSE);
        arm.setPosition(0.965);

        waitForStart();
        while (opModeIsActive()) {

            topLeftMotor.setPower(-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x);
            bottomLeftMotor.setPower(-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x);
            topRightMotor.setPower(-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x);
            bottomRightMotor.setPower(-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x);

            if (gamepad2.dpad_up) {
                if (arm.getPosition() > lap) arm.setPosition(arm.getPosition() - 0.001);
                else arm.setPosition(lap + 0.001);
            }

            if (gamepad2.dpad_down) {
                if (arm.getPosition() > hap) arm.setPosition(arm.getPosition() + 0.001);
                else arm.setPosition(hap - 0.001);
            }



            telemetry.addLine(String.format("Position, %f", arm.getPosition()));
            telemetry.update();
        }
    }
}
