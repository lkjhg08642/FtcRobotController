package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;

import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.hardware.bosch.JustLoggingAccelerationIntegrator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvPipeline;
import org.openftc.easyopencv.OpenCvWebcam;

@Autonomous(name="Left (B1/R1) Auto")
public class left extends LinearOpMode {
    BNO055IMU imu;
    private Orientation lastAngles = new Orientation();
    private double currentAngle = 0.0;
    DcMotorEx allMotors[] = new DcMotorEx[4];
    OpenCvWebcam webcam;
    Power_Play pipeline;

    private DcMotorEx topLeft;
    private DcMotorEx bottomLeft;
    private DcMotorEx bottomRight;
    private DcMotorEx topRight;

    public void runOpMode() {
        //Configuring Motors
        topLeft = hardwareMap.get(DcMotorEx.class,"topLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class,"bottomLeft");
        topRight = hardwareMap.get(DcMotorEx.class,"topRight");
        bottomRight = hardwareMap.get(DcMotorEx.class,"bottomRight");

        allMotors = new DcMotorEx[]{topLeft, topRight, bottomRight, bottomLeft};
        for (DcMotor motor : allMotors){
            motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        topLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);

        //Configuring Servos
        CRServo leftIntake = hardwareMap.crservo.get("leftIntake");
        CRServo rightIntake = hardwareMap.crservo.get("rightIntake");
        Servo leftArm = hardwareMap.servo.get("leftOrm");
        Servo rightArm = hardwareMap.servo.get("rightOrm");
        Servo gripper = hardwareMap.servo.get("gripper");
        Servo sliderLeft = hardwareMap.servo.get("sliderLeft");
        Servo sliderRight = hardwareMap.servo.get("sliderRight");
        rightArm.setDirection(Servo.Direction.REVERSE);

        //Declaring Variables
        double sliderPosUp = 0.475;
        double sliderPosDn = 0.06;
        double armPosUp = 0.575;
        double armPosDn = 0.045;

        //Init Servo Positions
        sliderLeft.setPosition(1);
        sliderRight.setPosition(0);
        leftArm.setPosition(armPosDn);
        rightArm.setPosition(armPosDn);
        gripper.setPosition(0);

        //Pipline Setup
        int cameraMonitorViewId = hardwareMap.appContext.getResources().getIdentifier("cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
        webcam = OpenCvCameraFactory.getInstance().createWebcam(hardwareMap.get(WebcamName.class, "webcam"), cameraMonitorViewId);
        pipeline = new Power_Play();
        webcam.setPipeline(pipeline);

        webcam.setMillisecondsPermissionTimeout(2500); // Timeout for obtaining permission is configurable. Set before opening.
        webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener(){
            @Override
            public void onOpened() {
                webcam.startStreaming(320, 240, OpenCvCameraRotation.UPSIDE_DOWN);
            }

            @Override
            public void onError(int errorCode) {
            }
        });

        //Turning setup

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
        int park;

        waitForStart();
        if(opModeIsActive()){
            //Color Detection
            park = 3;
            sleep(1000);
            telemetry.addData("roi color", pipeline.location);
            telemetry.addData("certainty percent", pipeline.ROIVal);

            telemetry.update();
            if(pipeline.location == Power_Play.Location.Red){
                park = 1;
            }else if (pipeline.location == Power_Play.Location.Green){
                park = 2;
            }else if (pipeline.location == Power_Play.Location.Blue){
                park = 3;
            }
            telemetry.addData("Parking Location", park);
            telemetry.update();
            //Setting gripper & Slides
            sliderLeft.setPosition(1 - sliderPosDn);
            sliderRight.setPosition(sliderPosDn);
            sleep(1000);
            gripper.setPosition(0.3);
            //Moving to the junction
            strafe(300,"L",100,500);
            move_fb(900,750,500);
            turnTo(180);
            strafe(1775,"R",750,500);
            //Scoring preload
            move_fb(50,50,500);
            turnTo(0);
            sleep(400);
            sliderLeft.setPosition(1 - sliderPosUp);
            sliderRight.setPosition(sliderPosUp);
            sleep(750);
            leftArm.setPosition(armPosUp);
            rightArm.setPosition(armPosUp);
            sleep(2000);
            gripper.setPosition(0);
            sleep(1500);
            leftArm.setPosition(armPosDn);
            rightArm.setPosition(armPosDn);
            sleep(1000);
            sliderLeft.setPosition(1 - sliderPosDn);
            sliderRight.setPosition(sliderPosDn);
            //Parking
            strafe(600,"L",750,500);
            if (park == 1){
                move_fb(2400,750,500);
                rightIntake.setPower(-1);
                leftIntake.setPower(1);
                sleep(2000);
                turnTo(90);
                rightIntake.setPower(1);
                leftIntake.setPower(-1);
                sleep(2000);
            }
            else if (park == 2){
                move_fb(1200, 750, 500);
                rightIntake.setPower(-1);
                leftIntake.setPower(1);
                sleep(2000);
                turnTo(90);
                rightIntake.setPower(1);
                leftIntake.setPower(-1);
                sleep(2000);
            }
            else{
                //Free Parking
            }
        }
    }
    //Movement Methods
    public void move(int fltarget, int frtarget, int brtarget, int bltarget, int velocity, int sleepTime){
        int[] targets = {fltarget, frtarget, brtarget, bltarget};
        int index = 0;
        for (DcMotorEx motor : allMotors){
            motor.setTargetPosition(motor.getCurrentPosition() + targets[index]);
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motor.setVelocity(velocity);
            index++;
        }
        while(opModeIsActive() && topRight.isBusy() && topLeft.isBusy() && bottomLeft.isBusy() && bottomRight.isBusy()){
            idle();
        }
        sleep(sleepTime);
    }

    public void strafe(int distance, @NonNull String direction, int velocity, int sleepTime){
        if (direction.equals("L")){
            move(-distance, distance, -distance, distance, velocity, sleepTime);
        }else{
            move(distance, -distance, distance, -distance, velocity, sleepTime);
        }
    }

    public void move_fb(int target, int velocity, int sleepTime) {
        move(target, target, target, target, velocity, sleepTime);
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
        topLeft.setPower(lF);
        topRight.setPower(rF);
        bottomLeft.setPower(lB);
        bottomRight.setPower(rB);
    }

    //More Pipeline Setup
    public static class Power_Play extends OpenCvPipeline {
        Mat mat = new Mat();
        double ROIVal;

        public enum Location {
            Red,
            Green,
            Blue
        }

        private Location location;

        static final Rect ROI = new Rect(
                //new Point(45,30),
                //new Point(120,200));

                new Point(65, 150),
                new Point(115, 220));

        //320, 240


        //new Point(200,35),
        //new Point(300,200));
        //bgr
        @Override
        public Mat processFrame(Mat input) {
            Scalar lowRed = new Scalar(0, 0, 100);
            Scalar highRed = new Scalar(80, 90, 255);

            Scalar lowGreen = new Scalar(60, 90, 30);
            Scalar highGreen = new Scalar(150, 225, 100);

            Scalar lowBlue = new Scalar(120, 45, 10);
            Scalar highBlue = new Scalar(255, 100, 50);

            Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2BGR);
            Core.inRange(mat, lowGreen, highGreen, mat);
            Mat subMat = mat.submat(ROI);
            ROIVal = Core.sumElems(subMat).val[0] / ROI.area() / 255;
//            return mat;
            if (ROIVal > 0.175) {
                location = Location.Green;
                return mat;
            } else {
                Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2BGR);
                Core.inRange(mat, lowRed, highRed, mat);
                Mat subMat1 = mat.submat(ROI);
                ROIVal = Core.sumElems(subMat1).val[0] / ROI.area() / 255;
                if (ROIVal > 0.3) {
                    location = Location.Red;
                    return mat;
                } else {
                    Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2BGR);
                    Core.inRange(mat, lowBlue, highBlue, mat);
                    Mat subMat2 = mat.submat(ROI);
                    ROIVal = Core.sumElems(subMat2).val[0] / ROI.area() / 255;
                    location = Location.Blue;
                    return mat;
                }
            }
        }

        public double bruh() {
            return Math.round(ROIVal * 100);
        }
    }
}
