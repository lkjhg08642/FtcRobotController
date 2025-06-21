package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "FTCLib Dual Motor PID Tuning", group = "Test")
public class FTCLibDualMotorPIDTuning extends LinearOpMode {

    private DcMotorEx topSlide, bottomSlide, intakeExtenison; // Two identical motors
    private PIDController pidController;

    private double targetPosition = ConstantValues.INTAKE_EXTENDED_POS; // Target position in encoder ticks
    private double p = 0.01, i = 0.0, d = 0.0; // Initial PID coefficients

    @Override
    public void runOpMode() {
        // Initialize motors
        topSlide = hardwareMap.get(DcMotorEx.class, "topSlideMotor");
        bottomSlide = hardwareMap.get(DcMotorEx.class, "bottomSlideMotor");
        intakeExtenison = hardwareMap.get(DcMotorEx.class, "intakeExtensionMotor");
        intakeExtenison.setDirection(DcMotorSimple.Direction.REVERSE);

        bottomSlide.setDirection(DcMotorSimple.Direction.REVERSE);

        // Reset and configure encoders
        bottomSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        topSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeExtenison.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        topSlide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bottomSlide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // Right motor does not use its encoder directly
        intakeExtenison.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        topSlide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bottomSlide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeExtenison.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize PID Controller
        pidController = new PIDController(p, i, d);

        telemetry.addLine("Use gamepad1 to adjust PID coefficients and target position:");
        telemetry.addLine("DPAD_UP/DOWN: Adjust P");
        telemetry.addLine("DPAD_LEFT/RIGHT: Adjust D");
        telemetry.addLine("A/B: Adjust target position");
        telemetry.addLine("Press START to run.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Adjust PID coefficients with gamepad input
            if (gamepad1.dpad_up) {
                p += 0.0001;
                pidController.setP(p);
                sleep(200); // Prevent rapid adjustments
            } else if (gamepad1.dpad_down) {
                p -= 0.0001;
                pidController.setP(p);
                sleep(200);
            }

            if (gamepad1.dpad_left) {
                d -= 0.0001;
                pidController.setD(d);
                sleep(200);
            } else if (gamepad1.dpad_right) {
                d += 0.0001;
                pidController.setD(d);
                sleep(200);
            }

            // Adjust target position
            if (gamepad1.a) {
                targetPosition += 50; // Increase by 50 encoder ticks
                sleep(200);
            } else if (gamepad1.b) {
                targetPosition -= 50; // Decrease by 50 encoder ticks
                sleep(200);
            }
            if (gamepad1.x)
                targetPosition = ConstantValues.INTAKE_EXTENDED_POS;
            if (gamepad1.y)
                targetPosition = ConstantValues.INTAKE_INIT_POS;

            // Get current position of the primary motor (left motor)
            double currentPosition = intakeExtenison.getCurrentPosition();//(topSlide.getCurrentPosition() + bottomSlide.getCurrentPosition()) / 2.0;//

            // Calculate the PID output
            double powerOutput = pidController.calculate(currentPosition, targetPosition);

            // Clamp motor power to prevent unsafe values
            powerOutput = Math.max(-1, Math.min(1, powerOutput));

            // Apply power to both motors
//            topSlide.setPower(powerOutput);
//            bottomSlide.setPower(powerOutput);
            intakeExtenison.setPower(powerOutput);

            // Telemetry for debugging and tuning
            telemetry.addData("P Coefficient", p);
            telemetry.addData("D Coefficient", d);
            telemetry.addData("Target Position", targetPosition);
            telemetry.addData("Current Position (Left Motor)", currentPosition);
            telemetry.addData("Power Output", powerOutput);
            telemetry.update();
        }
    }
}
