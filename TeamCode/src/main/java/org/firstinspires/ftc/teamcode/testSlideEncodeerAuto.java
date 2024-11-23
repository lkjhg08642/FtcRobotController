package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Autonomous(name = "testSlideEncodeerAuto")
public class testSlideEncodeerAuto extends LinearOpMode {
    private DcMotorEx topSlide, bottomSlide;

    @Override
    public void runOpMode() throws InterruptedException {
        topSlide = hardwareMap.get(DcMotorEx.class, "topSlideMotor");
        bottomSlide = hardwareMap.get(DcMotorEx.class, "bottomSlideMotor");
        topSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        topSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        topSlide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bottomSlide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        waitForStart();
        if (opModeIsActive()) {
            topSlide.setTargetPosition(500);
            topSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            topSlide.setPower(0.5);
            while (topSlide.isBusy()) {
                bottomSlide.setPower(0.5);
                telemetry.addData("ticks of slides:", topSlide.getCurrentPosition());
                telemetry.update();
            }
            topSlide.setPower(0);
            bottomSlide.setPower(0);
            sleep(5000);
        }
    }
}
