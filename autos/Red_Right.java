package org.firstinspires.ftc.teamcode;
import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.hardware.bosch.JustLoggingAccelerationIntegrator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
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
import org.openftc.easyopencv.OpenCvInternalCamera;
import org.openftc.easyopencv.OpenCvPipeline;

@Autonomous(name = "1 Red Right")
public class Red_Right extends LinearOpMode {
    private DcMotorEx frontLeft;
    private DcMotorEx bottomLeft;
    private DcMotorEx bottomRight;
    private DcMotorEx frontRight;
    private DcMotorEx[] allMotors = new DcMotorEx[4];

    BNO055IMU imu;
    private Orientation lastAngles = new Orientation();
    private double currentAngle = 0.0;

    OpenCvInternalCamera phoneCam;
    Power_Play pipeline;

    @Override
    public void runOpMode() {
        int cameraMonitorViewId = hardwareMap.appContext.getResources().getIdentifier("cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
        phoneCam = OpenCvCameraFactory.getInstance().createInternalCamera(OpenCvInternalCamera.CameraDirection.BACK, cameraMonitorViewId);
        pipeline = new Power_Play();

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

        frontLeft = hardwareMap.get(DcMotorEx.class, "topLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class, "bottomLeft");
        bottomRight = hardwareMap.get(DcMotorEx.class, "bottomRight");
        frontRight = hardwareMap.get(DcMotorEx.class, "topRight");
        allMotors = new DcMotorEx[]{frontLeft, frontRight, bottomRight, bottomLeft};

        for (DcMotor motor : allMotors){
            motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);

        //Configuring Servos
        CRServo leftIntake = hardwareMap.crservo.get("leftIntake");
        CRServo rightIntake = hardwareMap.crservo.get("rightIntake");
        Servo leftArm = hardwareMap.servo.get("leftOrm");
        Servo rightArm = hardwareMap.servo.get("rightOrm");
        Servo sliderLeft = hardwareMap.servo.get("sliderLeft");
        Servo sliderRight = hardwareMap.servo.get("sliderRight");
        Servo gripper = hardwareMap.servo.get("gripper");

        rightArm.setDirection(Servo.Direction.REVERSE);

        sliderLeft.setPosition(1);
        sliderRight.setPosition(0);
        leftArm.setPosition(1);
        rightArm.setPosition(1);

        //Declaring Variables
        boolean linkageUp = false;
        boolean armUp = false;
        double sliderPos = 0.475;
        double armPos = 0.425;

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

        /*-----------------------------------------------------------------------------------------*/
        waitForStart();
        //45.2849575 ticks per inch
        if(opModeIsActive()){
            int park;
            sleep(500);
            telemetry.addData("roi color", pipeline.location);
            telemetry.addData("certainty percent", pipeline.ROIVal);
            telemetry.update();
            if(pipeline.location == Power_Play.Location.Red){
                park = 1;
            }else if (pipeline.location == Power_Play.Location.Green){
                park = 2;
            }else{
                park = 3;
            }

            move_fb(200,500, 250);
            strafe(400,"R", 500, 250);
            move_fb(2715,1000,500);
            turnTo(90);

            gripper.setPosition(0);
            sliderLeft.setPosition(1 - sliderPos);
            sliderRight.setPosition(sliderPos);
            sleep(750);
            leftArm.setPosition(armPos);
            rightArm.setPosition(armPos);
            sleep(750);
            gripper.setPosition(0.25);
            sleep(750);
            gripper.setPosition(0);
            leftArm.setPosition(1);
            rightArm.setPosition(1);
            sliderLeft.setPosition(1);
            sliderRight.setPosition(0);

            turnTo(0);

            move_fb(-1100,1000,500);

            switch(park){
                case 1:
                    strafe(750, "R", 1000, 500);
                case 3:
                    strafe(750, "L", 1000, 500);
            }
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

    public static class Power_Play extends OpenCvPipeline{
        Mat mat = new Mat();
        double ROIVal;

        public enum Location{
            Red,
            Green,
            Blue
        }

        private Location location;

        static final Rect ROI = new Rect(
                //new Point(45,30),
                //new Point(120,200));

                new Point(140,160),
                new Point(160,200));

        //new Point(200,35),
        //new Point(300,200));
        @Override
        public Mat processFrame(Mat input){
            Scalar lowRed = new Scalar(0, 0, 170);
            Scalar highRed = new Scalar(30, 40, 190);

            Scalar lowGreen = new Scalar(80, 120, 40);
            Scalar highGreen = new Scalar(255, 130, 75);

            Scalar lowBlue = new Scalar(120, 45, 10);
            Scalar highBlue = new Scalar(150, 75, 20);

            Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2BGR);
            Core.inRange(mat, lowGreen, highGreen, mat);
            Mat subMat = mat.submat(ROI);
            ROIVal = Core.sumElems(subMat).val[0] / ROI.area()/255;
            // telemetry.addData("val", ROIVal);
            // telemetry.update();
            // return mat;
            if(ROIVal > 0.2){
                location = Location.Green;
                return mat;
            }else{
                Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2BGR);
                Core.inRange(mat, lowRed, highRed, mat);
                Mat subMat1 = mat.submat(ROI);
                ROIVal = Core.sumElems(subMat1).val[0] / ROI.area()/255;
                if(ROIVal > 0.4){
                    location = Location.Red;
                    return mat;
                }else{
                    Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2BGR);
                    Core.inRange(mat, lowBlue, highBlue, mat);
                    Mat subMat2 = mat.submat(ROI);
                    ROIVal = Core.sumElems(subMat2).val[0] / ROI.area()/255;
                    location = Location.Blue;
                    return mat;
                }
            }
        }
        public double bruh(){
            return Math.round(ROIVal*100);
        }
    }
}
