package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "teleop", group = "")
public class penguinsteleopcodething extends LinearOpMode {
    private DcMotor frontLeft;
    private DcMotor bottomLeft;
    private DcMotor bottomRight;
    private DcMotor frontRight;
    private DcMotor ConvMotor;

    @Override
    public void runOpMode() {
        frontLeft = hardwareMap.dcMotor.get("frontLeft");
        bottomLeft = hardwareMap.dcMotor.get("bottomLeft");
        bottomRight = hardwareMap.dcMotor.get("bottomRight");
        frontRight = hardwareMap.dcMotor.get("frontRight");
        ConvMotor = hardwareMap.dcMotor.get("ConvMotor");
        //
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);
        waitForStart();
        while (opModeIsActive()) {
            frontRight.setPower(-gamepad1.right_stick_y -gamepad1.right_stick_x -gamepad1.left_stick_x);
            frontLeft.setPower(-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x);
            bottomRight.setPower(-gamepad1.right_stick_y + gamepad1.right_stick_x -gamepad1.left_stick_x);
            bottomLeft.setPower(-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x);

            //if
            if(gamepad2.dpad_up == true){
                ConvMotor.setPower(-1);
            } else if (gamepad2.dpad_down == true){
                ConvMotor.setPower(1);
            } else if (gamepad2.a){
                ConvMotor.setPower(0);
            }

        }
    }
}
