package org.firstinspires.ftc.teamcode.auto_cheeses;

import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.hardware.bosch.JustLoggingAccelerationIntegrator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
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

@Autonomous(name = "4 red duck")
public class PEPPERJACK_cheese extends LinearOpMode {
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
    double motorPower = 0;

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
        DcMotor Cap = hardwareMap.dcMotor.get("Cap");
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
            sleep(1000);
            telemetry.addData("thing",pipeline.position); //shows position
            telemetry.addData("position1", pipeline.avg1);
            telemetry.addData("position2", pipeline.avg2);
            telemetry.update();

            int level = 0; //0 is high, 1 is mid, 2 is low
            if(pipeline.position == FreightFrenzy.CapPosition.CAPLEFT){
                level = 0;
            }else if(pipeline.position == FreightFrenzy.CapPosition.CAPMIDDLE){
                level = 1;
            }else if(pipeline.position == FreightFrenzy.CapPosition.CAPRIGHT){
                level = 2;
            }
            move_fb(300,200,100);
            Cap.setTargetPosition(1000);
            Cap.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            Cap.setPower(1);
            turnTo(300);

            move_fb(-550,400, 750);
            move_fb(-50,100, 250);
            //-700

            CaroMotor.setPower(-0.5);
            sleep(5500);
            CaroMotor.setPower(0);

            turnTo(270);
            strafe(100,"L",400,500);
            move_fb(-100, 300, 250);
            strafe(850,"L",400,500);
            turnTo(270);

            switch (level){
                //low
                case 0:
                    lift(450, 1, 0);
                    ahpos = 0.7;
                    break;
                //mid
                case 1:
                    lift(825, 1, 0);
                    break;
                case 2:
                    lift(1300, 1, 0);
                    break;
            }

            //400
            move_fb(600,500,0);
            move_fb(100,100,500);

            ah.setPosition(ahpos);
            sleep(900);
            ah.setPosition(0.12);

            lift(0,0.5, 0);

            move_fb(-700,600,750);
            Cap.setTargetPosition(0);
            Cap.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            Cap.setPower(1);
            strafe(250,"R", 400, 500);

            move_fb(-200,500,500);

            sleep(1000);
        }
    }

    public void move_fb(int target, int velocity, int sleepTime){
        for (DcMotorEx motor : allMotors){
            motor.setTargetPosition(motor.getCurrentPosition() + target);
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motor.setVelocity(velocity);
        }
        while(opModeIsActive() && frontRight.isBusy() && frontLeft.isBusy() && bottomLeft.isBusy() && bottomRight.isBusy()){
            idle();
        }
        sleep(sleepTime);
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
    public void lift(int lifttarget, double speed, int sleepTime){
        LineMotor.setTargetPosition(lifttarget);
        LineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        LineMotor.setPower(speed);
        sleep(sleepTime);
    }

    double oneDegree = 5.6;
    public void turn(int degrees, String direction, int velocity, int sleepTime){
        if (direction.equals("L")){
            frontLeft.setTargetPosition(frontLeft.getCurrentPosition() + (int) (-degrees*oneDegree));
            frontRight.setTargetPosition(frontRight.getCurrentPosition() + (int) (degrees*oneDegree));
            bottomLeft.setTargetPosition(bottomLeft.getCurrentPosition() + (int) (-degrees*oneDegree));
            bottomRight.setTargetPosition(bottomRight.getCurrentPosition() + (int) (degrees*oneDegree));
        }else{
            frontLeft.setTargetPosition(frontLeft.getCurrentPosition() + (int) (degrees*oneDegree));
            frontRight.setTargetPosition(frontRight.getCurrentPosition() + (int) (-degrees*oneDegree));
            bottomLeft.setTargetPosition(bottomLeft.getCurrentPosition() + (int) (degrees*oneDegree));
            bottomRight.setTargetPosition(bottomRight.getCurrentPosition() + (int) (-degrees*oneDegree));
        }
        for (DcMotorEx motor : allMotors){
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motor.setVelocity(velocity);
        }
        while(opModeIsActive() && frontRight.isBusy() && frontLeft.isBusy() && bottomLeft.isBusy() && bottomRight.isBusy()){
            idle();
        }
        sleep(sleepTime);

    }
    public void strafe(int distance, String direction, int velocity, int sleepTime){
        if (direction.equals("L")){
            frontLeft.setTargetPosition(frontLeft.getCurrentPosition() + (-distance));
            frontRight.setTargetPosition(frontRight.getCurrentPosition() + distance);
            bottomLeft.setTargetPosition(bottomLeft.getCurrentPosition() + distance);
            bottomRight.setTargetPosition(bottomRight.getCurrentPosition() + (-distance));
        }else{
            frontLeft.setTargetPosition(frontLeft.getCurrentPosition() + distance);
            frontRight.setTargetPosition(frontRight.getCurrentPosition() + (-distance));
            bottomLeft.setTargetPosition(bottomLeft.getCurrentPosition() + (-distance));
            bottomRight.setTargetPosition(bottomRight.getCurrentPosition() + distance);
        }

        for (DcMotorEx motor : allMotors){
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motor.setVelocity(velocity);
        }
        while(opModeIsActive() && frontRight.isBusy() && frontLeft.isBusy() && bottomLeft.isBusy() && bottomRight.isBusy()){
            idle();
        }
        sleep(sleepTime);
    }
    public void dump(){
        ah.setPosition(0.65);
        sleep(900);
        ah.setPosition(0.12);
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

        while (opModeIsActive() && Math.abs(error) > 1) {
            double motorPower = (error < 0 ? -0.3 : 0.3);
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

    public static class FreightFrenzy extends OpenCvPipeline
    {
        /*
         * An enum to define position
         */

        public enum CapPosition
        {
            CAPLEFT,
            CAPMIDDLE,
            CAPRIGHT
        }

        /*
         * Some color constants
         */
        static final Scalar BLUE = new Scalar(65, 135, 245);

        /*Point(x,y) is the place where the top left of the box is set!!*/
        //tweak if u want
        static final Point REGION1_TOPLEFT_ANCHOR_POINT = new Point(43,175);
        static final Point REGION2_TOPLEFT_ANCHOR_POINT = new Point (225,175);

        //might change
        //static final Point REGION1_TOPLEFT_ANCHOR_POINT = new Point(10,185);
        //static final Point REGION2_TOPLEFT_ANCHOR_POINT = new Point (220,185);


        //how big box is
        static final int REGION_WIDTH = 45;
        static final int REGION_HEIGHT = 35;


        int CAP_THRES = 124;
        int bruh_cap = 132;
        //132, 124


        Point region1_pointA = new Point(
                REGION1_TOPLEFT_ANCHOR_POINT.x,
                REGION1_TOPLEFT_ANCHOR_POINT.y);
        Point region1_pointB = new Point(
                REGION1_TOPLEFT_ANCHOR_POINT.x + REGION_WIDTH,
                REGION1_TOPLEFT_ANCHOR_POINT.y + REGION_HEIGHT);

        Point region2_pointA = new Point(
                REGION2_TOPLEFT_ANCHOR_POINT.x,
                REGION2_TOPLEFT_ANCHOR_POINT.y);
        Point region2_pointB = new Point(
                REGION2_TOPLEFT_ANCHOR_POINT.x + REGION_WIDTH,
                REGION2_TOPLEFT_ANCHOR_POINT.y + REGION_HEIGHT);
        /*
         * Working variables
         */
        Mat region1_Cb,region2_Cb;
        Mat YCrCb = new Mat();
        Mat Cb = new Mat();
        int avg1,avg2;

        // Volatile since accessed by OpMode thread w/o synchronization
        private volatile CapPosition position = CapPosition.CAPRIGHT;

        /*
         * This function takes the RGB frame, converts to YCrCb,
         * and extracts the Cb channel to the 'Cb' variable
         */
        void inputToCb(Mat input)
        {
            Imgproc.cvtColor(input, YCrCb, Imgproc.COLOR_RGB2YCrCb);
            Core.extractChannel(YCrCb, Cb, 1);
        }

        @Override
        public void init(Mat firstFrame)
        {
            inputToCb(firstFrame);

            region1_Cb = Cb.submat(new Rect(region1_pointA, region1_pointB));
            region2_Cb = Cb.submat(new Rect(region2_pointA, region2_pointB));
        }

        @Override
        public Mat processFrame(Mat input)
        {
            inputToCb(input);

            avg1 = (int) Core.mean(region1_Cb).val[0];
            avg2 = (int) Core.mean(region2_Cb).val[0];

            Imgproc.rectangle(
                    input, // Buffer to draw on
                    region1_pointA, // First point which defines the rectangle
                    region1_pointB, // Second point which defines the rectangle
                    BLUE, // The color the rectangle is drawn in
                    2); // Thickness of the rectangle lines

            Imgproc.rectangle(
                    input, // Buffer to draw on
                    region2_pointA, // First point which defines the rectangle
                    region2_pointB, // Second point which defines the rectangle
                    BLUE, // The color the rectangle is drawn in
                    2); // Negative thickness means solid fill

            position = CapPosition.CAPRIGHT; // Record our analysis
            if (avg1 <= bruh_cap && avg2 >= CAP_THRES){
                position = CapPosition.CAPLEFT;
            }else if (avg2 <= bruh_cap && avg1 >= CAP_THRES){
                position = CapPosition.CAPMIDDLE;
            }else{
                position = CapPosition.CAPRIGHT;
            }
            return input;
        }

        public int getAnalysis()
        {
            return avg1;
        }
    }

}
