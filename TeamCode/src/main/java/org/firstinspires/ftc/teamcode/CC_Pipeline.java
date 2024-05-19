package org.firstinspires.ftc.teamcode;

import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvPipeline;

public class CC_Pipeline extends OpenCvPipeline {
    private Mat mat = new Mat();
    private Mat returnMat = new Mat();
    private double middleValue;
    private double outerValue;
    String outerLocation;
    final Rect middleROI;
    final Rect outerROI;
    final Scalar lowColor;
    final Scalar highColor;

    public enum Location {
        Left,
        Middle,
        Right
    }

    public CC_Pipeline(String l, Rect middle, Rect outer, Scalar lColor, Scalar hColor) {
        outerLocation = l;
        middleROI = middle;
        outerROI = outer;
        lowColor = lColor;
        highColor = hColor;

    }

    public Location location;
    @Override
    public Mat processFrame(Mat orgInput) {
        Mat input = new Mat();
        Core.flip(orgInput, input, 0);
        Scalar COLOR = new Scalar(100,100,100);

        Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2RGB);

        Core.inRange(mat, lowColor, highColor, returnMat);
        Mat subMatMiddleBlue = returnMat.submat(middleROI);
        middleValue = (Core.sumElems(subMatMiddleBlue).val[0] / middleROI.area() / 255) * 100;

        Core.inRange(mat, lowColor, highColor, returnMat);
        Mat subMatLeftBlue = returnMat.submat(outerROI);
        outerValue = (Core.sumElems(subMatLeftBlue).val[0] / outerROI.area() / 255) * 100;

//            Object [][] results = {{Location.Middle, middleBlue}, {Location.Left, leftBlue}};
//            Arrays.sort(results, (b, a) -> (int) (Math.round((Double) a[1]) - Math.round((Double) b[1])));
//
//            if ((double)results[0][1] < 2){
//                location = Location.Right;
//            }else{
//                location = (Location) results[0][0];
//            }

        if (middleValue > outerValue && middleValue > 25){
            location = Location.Middle;
        }
        else {
            if (outerValue > middleValue && outerValue > 25) {
                if (outerLocation.equals("Left"))
                    location = Location.Left;
                else if (outerLocation.equals("Right"))
                    location = Location.Right;
            }
            else {
                if (outerLocation.equals("Left"))
                    location = Location.Left;
                else if (outerLocation.equals("Right"))
                    location = Location.Right;
            }
        }
        Imgproc.rectangle(
                returnMat, // Buffer to draw on
                outerROI,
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