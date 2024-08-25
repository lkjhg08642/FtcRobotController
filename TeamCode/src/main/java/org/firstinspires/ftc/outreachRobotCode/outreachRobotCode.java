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
    DcMotor angleControl;
    DcMotor turret;
    DcMotor intake;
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
        angleControl = hardwareMap.dcMotor.get("tilt");
        turret = hardwareMap.dcMotor.get("turret");
        intake = hardwareMap.dcMotor.get("intake");

        angleControl.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotor[] motors = {topLeftMotor, bottomLeftMotor, topRightMotor, bottomRightMotor, extender, angleControl};
        for (DcMotor motor : motors)
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

//        extender.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        angleControl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        extender.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        angleControl.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        extender.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        waitForStart();
        while (opModeIsActive()) {

            topLeftMotor.setPower(-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x);
            bottomLeftMotor.setPower(-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x);
            topRightMotor.setPower(-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x);
            bottomRightMotor.setPower(-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x);

            intake.setPower(-gamepad2.left_stick_y/2);
            moveSlide(angleControl, Math.abs(gamepad2.right_stick_y) * 500, 0.5);
            moveSlide(turret, gamepad2.right_stick_x * 280, 0.5);

            telemetry.addData("Position: ", turret.getCurrentPosition());
            telemetry.update();
        }
    }
    public void moveSlide(DcMotor motor, double moveVal, double power) {
        motor.setTargetPosition((int) moveVal);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setPower(power);
    }
}
