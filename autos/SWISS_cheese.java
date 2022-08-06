package org.firstinspires.ftc.teamcode.auto_cheeses;
import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.hardware.bosch.JustLoggingAccelerationIntegrator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.teamcode.IMUstuff.TurnPIDController;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvInternalCamera;
import org.openftc.easyopencv.OpenCvPipeline;

@Autonomous(name = "1 blue warehouse")
public class SWISS_cheese extends LinearOpMode {
    private DcMotorEx frontLeft;
    private DcMotorEx bottomLeft;
    private DcMotorEx bottomRight;
    private DcMotorEx frontRight;
    private DcMotorEx LineMotor;
    private DcMotorEx[] allMotors = new DcMotorEx[4];
    private DcMotor IntakeMotor;
    Servo intakeServo;
    Servo ah;

    BNO055IMU imu;
    private Orientation lastAngles = new Orientation();
    private double currentAngle = 0.0;

    OpenCvInternalCamera phoneCam;
    FreightFrenzy pipeline;

    @Override
    public void runOpMode() {
        int cameraMonitorViewId = hardwareMap.appContext.getResources().getIdentifier("cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
        phoneCam = OpenCvCameraFactory.getInstance().createInternalCamera(OpenCvInternalCamera.CameraDirection.BACK, cameraMonitorViewId);
        pipeline = new FreightFrenzy();

        phoneCam.setPipeline(pipeline);

        phoneCam.setViewportRenderingPolicy(OpenCvCamera.ViewportRenderingPolicy.OPTIMIZE_VIEW);

        phoneCam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                phoneCam.startStreaming(320, 240, OpenCvCameraRotation.SIDEWAYS_RIGHT);
            }

            @Override
            public void onError(int errorCode) {

            }
        });

        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class, "bottomLeft");
        bottomRight = hardwareMap.get(DcMotorEx.class, "bottomRight");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        LineMotor = hardwareMap.get(DcMotorEx.class, "LineMotor");
        allMotors = new DcMotorEx[]{frontLeft, frontRight, bottomRight, bottomLeft};
        DcMotor intakeMotor = hardwareMap.dcMotor.get("IntakeMotor");
        DcMotor CaroMotor = hardwareMap.dcMotor.get("CaroMotor");
        intakeServo = hardwareMap.servo.get("intakeServo");
        ah = hardwareMap.servo.get("ah");

        for (DcMotor motor : allMotors){
            motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        LineMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        frontLeft.setDirection(DcMotorEx.Direction.REVERSE);
        bottomLeft.setDirection(DcMotorEx.Direction.REVERSE);
        intakeServo.setPosition(0.1);
        ah.setPosition(0.12);
        ColorRangeSensor Det = hardwareMap.get(ColorRangeSensor.class, "Det");

        BNO055IMU.Parameters parameters = new BNO055IMU.Parameters();
        parameters.angleUnit           = BNO055IMU.AngleUnit.DEGREES;
        parameters.accelUnit           = BNO055IMU.AccelUnit.METERS_PERSEC_PERSEC;
        parameters.calibrationDataFile = "BNO055IMUCalibration.json"; // see the calibration sample opmode
        parameters.loggingEnabled      = true;
        parameters.loggingTag          = "IMU";
        parameters.accelerationIntegrationAlgorithm = new JustLoggingAccelerationIntegrator();

        // Retrieve and initialize the IMU. We expect the IMU to be attached to an I2C port
        // on a Core Device Interface Module, configured to be a sensor of type "AdaFruit IMU",
        // and named "imu".
        imu = hardwareMap.get(BNO055IMU.class, "imu");
        imu.initialize(parameters);
        double ahpos = 0.65;

        /*-----------------------------------------------------------------------------------------*/
        waitForStart();
        if (opModeIsActive()){
            sleep(500);
            telemetry.addData("cap location", pipeline.location);
            telemetry.addData("left%", pipeline.bruh());
            telemetry.addData("middle%", pipeline.why());
            telemetry.update();

            int level = 0; //0 is high, 1 is mid, 2 is low
            if(pipeline.location == FreightFrenzy.Location.Left){
                level = 0;
            }else if(pipeline.location == FreightFrenzy.Location.Middle){
                level = 1;
            }else{
                level = 2;
            }

            switch (level){
                case 0:
                    lift(450, 1, 0);
                    ahpos = 0.7;
                    break;
                case 1:
                    lift(775, 1, 0);
                    break;
                case 2:
                    lift(1300, 1, 0);
                    break;
            }

            move(175, -200, 200, -175, 700, 250);
            move(1025,350,350,1025,700,750);
            ah.setPosition(ahpos);
            sleep(750);
            ah.setPosition(0.12);
            lift(0,0.5,0);
            move_fb(-50, 300, 250);
            turnTo(280);
            strafe(200,"R",800,250);
            move_fb(-1200,600,250);
            turnTo(300);
            for (DcMotor motor : allMotors){
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            ah.setPosition(0);
            intakeServo.setPosition(0.13);
            intakeMotor.setPower(-0.6);
            for (DcMotor motor : allMotors){
                motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            while(opModeIsActive() && Det.getDistance(DistanceUnit.CM) > 3){
                for (DcMotor motor : allMotors){
                    motor.setPower(-0.2);
                    telemetry.addData("intaking","");
                }
            }
            intakeMotor.setPower(0.6);
            telemetry.addData("intook done","");
            sleep(500);
            intakeMotor.setPower(0);
            intakeServo.setPosition(0.1);
            for (DcMotor motor : allMotors){
                motor.setTargetPosition(0);
                motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                motor.setPower(0.4);
            }
            turnTo(270);
            move_fb(1200,600,250);
            lift(1300, 1, 0);
            turnTo(315);
            move_fb(625, 500, 250);
            ah.setPosition(ahpos);
            sleep(750);
            ah.setPosition(0.12);
            lift(0, 1, 0);
            turnTo(270);
            move_fb(-1200, 700, 250);
            strafe(100,"R",600,250);
        }
    }

    public void move(int fltarget, int frtarget, int brtarget, int bltarget, int velocity, int sleepTime){
        int[] targets = {fltarget, frtarget, brtarget, bltarget};
        int index = 0;
        for (DcMotorEx motor : allMotors){
            motor.setTargetPosition(motor.getCurrentPosition() + targets[index]);
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motor.setVelocity(velocity);
            index++;
        }
        while(opModeIsActive() && frontRight.isBusy() && frontLeft.isBusy() && bottomLeft.isBusy() && bottomRight.isBusy()){
            idle();
        }
        sleep(sleepTime);
    }

    public void strafe(int distance, String direction, int velocity, int sleepTime){
        if (direction.equals("L")){
            move(-distance, distance, -distance, distance, velocity, sleepTime);
        }else{
            move(distance, -distance, distance, -distance, velocity, sleepTime);
        }
    }

    public void move_fb(int target, int velocity, int sleepTime) {
        move(target, target, target, target, velocity, sleepTime);
    }

    public void lift(int lifttarget, double speed, int sleepTime){
        LineMotor.setTargetPosition(lifttarget);
        LineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        LineMotor.setPower(speed);
        sleep(sleepTime);
    }

    // resets currAngle Value
    public void resetAngle() {
        lastAngles = imu.getAngularOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES);
        currentAngle = 0;
    }

    public double getAngle() {
        // Get current orientation
        Orientation orientation = imu.getAngularOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES);

        // Change in angle = current angle - previous angle
        double deltaAngle = orientation.firstAngle - lastAngles.firstAngle;

        // Gyro only ranges from -179 to 180
        // If it turns -1 degree over from -179 to 180, subtract 360 from the 359 to get -1
        if (deltaAngle < -180) {
            deltaAngle += 360;
        } else if (deltaAngle > 180) {
            deltaAngle -= 360;
        }

        // Add change in angle to current angle to get current angle
        currentAngle += deltaAngle;
        lastAngles = orientation;
        telemetry.addData("gyro", orientation.firstAngle);
        return currentAngle;
    }

    public void turn(double degrees){
        resetAngle();

        double error = degrees;

        while (opModeIsActive() && Math.abs(error) > 2) {
            double motorPower = (error < 0 ? -0.35 : 0.35);
            power(-motorPower, motorPower, -motorPower, motorPower);
            error = degrees - getAngle();
            telemetry.addData("error", error);
            telemetry.update();
        }
        allPower(0);
    }

    public void turnTo(double degrees){
        Orientation orientation = imu.getAngularOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES);
        double error = degrees - orientation.firstAngle;
        if (error > 180) {
            error -= 360;
        } else if (error < -180) {
            error += 360;
        }
        turn(error);
    }

    public void allPower(double p){
        power(p,p,p,p);
    }

    public void power(double lF, double rF, double lB, double rB){
        for (DcMotorEx motor : allMotors){
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        frontLeft.setPower(lF);
        frontRight.setPower(rF);
        bottomLeft.setPower(lB);
        bottomRight.setPower(rB);
    }

    public static class FreightFrenzy extends OpenCvPipeline{
        Mat mat = new Mat();
        double leftValue;
        double middleValue;

        public enum Location{
            Left,
            Middle,
            Right,
            None
        }

        private Location location;

        static final Rect Left_ROI = new Rect(
            new Point(10,175),
            new Point(55,210));

        static final Rect Middle_ROI = new Rect(
            new Point (200,175),
            new Point (250,210));

        static double Percent_Color_threshold = 0.6;

        @Override
        public Mat processFrame(Mat input){
            Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGB2HSV);
            Scalar lowHLS = new Scalar(0, 20, 150);
            Scalar highHLS = new Scalar(180, 100, 255);
            //0, 23, 56
            //180, 35, 90

            Core.inRange(mat, lowHLS, highHLS, mat);
            Mat left = mat.submat(Left_ROI);
            Mat middle = mat.submat(Middle_ROI);

            leftValue = Core.sumElems(left).val[0] / Left_ROI.area()/255;
            middleValue = Core.sumElems(middle).val[0] / Middle_ROI.area()/255;

            boolean capLeft = leftValue > Percent_Color_threshold;
            boolean capMiddle = middleValue > Percent_Color_threshold;

            if (capLeft && capMiddle){
                if (leftValue > middleValue){
                    location = Location.Left;
                }else {
                    location = Location.Right;
                }
            }else if(capLeft){
                location = Location.Left;
            }else if(capMiddle){
                location = Location.Middle;
            }else{
                location = Location.None;
            }

            return input;
        }
        public double bruh(){
            return Math.round(leftValue*100);
        }
        public double why(){
            return Math.round(middleValue*100);
        }
    }
}
