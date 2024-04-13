package org.firstinspires.ftc.teamcode;

import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvPipeline;

public class Center_Stage extends OpenCvPipeline {
    private Mat mat = new Mat();
    private Mat returnMat = new Mat();
    private double middleBlue;
    private double leftBlue;
    private Scalar lowBlue;
    private Scalar highBlue;
    private Rect middleROI;
    private Rect leftROI;

    public Center_Stage(Rect m, Rect l, Scalar lowblue, Scalar highblue) {
        middleROI = m;
        leftROI = l;
        lowBlue = lowblue;
        highBlue = highblue;
    }

    public enum Location {
        Left,
        Middle,
        Right
    }

    // top left and bottom right corners
//    middleROI = new Rect(
//            new Point(73, 145),
//            new Point(108, 185));
//
//    leftROI = new Rect(
//            new Point(245, 150),
//            new Point(280, 190));

    public Location location;
    @Override
    public Mat processFrame(Mat orgInput) {
        Mat input = new Mat();
        Core.flip(orgInput, input, 0);
//        Scalar lowBlue = new Scalar(0, 0, 80);
//        Scalar highBlue = new Scalar(85, 115, 255);
        Scalar COLOR = new Scalar(100,100,100);

        Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2RGB);

        Core.inRange(mat, lowBlue, highBlue, returnMat);
        Mat subMatMiddleBlue = returnMat.submat(middleROI);
        middleBlue = (Core.sumElems(subMatMiddleBlue).val[0] / middleROI.area() / 255) * 100;

        Core.inRange(mat, lowBlue, highBlue, returnMat);
        Mat subMatLeftBlue = returnMat.submat(leftROI);
        leftBlue = (Core.sumElems(subMatLeftBlue).val[0] / leftROI.area() / 255) * 100;

//            Object [][] results = {{Location.Middle, middleBlue}, {Location.Left, leftBlue}};
//            Arrays.sort(results, (b, a) -> (int) (Math.round((Double) a[1]) - Math.round((Double) b[1])));
//
//            if ((double)results[0][1] < 2){
//                location = Location.Right;
//            }else{
//                location = (Location) results[0][0];
//            }

        if (middleBlue > leftBlue && middleBlue > 25){
            location = Location.Middle;
        }else if (leftBlue > middleBlue && leftBlue > 25){
            location = Location.Left;
        }else{
            location = Location.Right;
        }
        Imgproc.rectangle(
                returnMat, // Buffer to draw on
                leftROI,
                COLOR, // The color the rectangle is drawn in
                2); // Thickness of the rectangle lines

        Imgproc.rectangle(
                returnMat, // Buffer to draw on
                middleROI,
                COLOR, // The color the rectangle is drawn in
                2);
        return returnMat;
    }
}