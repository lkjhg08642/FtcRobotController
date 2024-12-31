package org.firstinspires.ftc.teamcode.cameraclasses;

import org.opencv.core.CvType;
import org.opencv.core.Mat;

public class RealWorldCoordinates {
    private Mat cameraMatrix;
    private double fx;
    private double fy;
    private double cx;
    private double cy;

    public RealWorldCoordinates() {
        // Intrinsic matrix
        cameraMatrix = getCameraMatrix();

        fx = cameraMatrix.get(0, 0)[0];
        fy = cameraMatrix.get(1, 1)[0];
        cx = cameraMatrix.get(0, 2)[0];
        cy = cameraMatrix.get(1, 2)[0];
    }

    public double[] convertToRealWorldCoordinates(double x, double y, double depth, double yaw) {
        // Step 1: Calculate wall coordinates (projection on the wall plane)
        depth += 0.375;
        double wallX = depth * Math.tan((x - cx) / fx);
        double wallY = depth * Math.tan((y - cy) / fy);

        // Step 2: Calculate the true depth of the object
        double objectDepth = Math.sqrt(Math.pow(depth, 2) + Math.pow(wallX, 2) + Math.pow(wallY, 2));

        // Step 3: Create the yaw rotation matrix
        double[][] R_yaw = {
                {Math.cos(yaw), 0, Math.sin(yaw)},
                {0, 1, 0},
                {-Math.sin(yaw), 0, Math.cos(yaw)}
        };

        // Step 4: Calculate real-world coordinates in the camera frame
        double[] cameraFrameCoordinates = {
                (x - cx) * objectDepth / fx,  // X in camera frame
                (y - cy) * objectDepth / fy,  // Y in camera frame
                objectDepth                   // Z in camera frame
        };

        // Step 5: Apply yaw rotation to transform to the world frame
        double worldX = R_yaw[0][0] * cameraFrameCoordinates[0] +
                R_yaw[0][2] * cameraFrameCoordinates[2];
        double worldY = cameraFrameCoordinates[1]; // Y remains unchanged (no pitch or roll)
        double worldZ = R_yaw[2][0] * cameraFrameCoordinates[0] +
                R_yaw[2][2] * cameraFrameCoordinates[2];

        return new double[]{worldX, worldY, worldZ};
    }

    public static Mat getCameraMatrix() {
        Mat cameraMatrix = Mat.zeros(3, 3, CvType.CV_64F);

        // Set intrinsic parameters
        cameraMatrix.put(0, 0, 626.909f);  // fx
        cameraMatrix.put(1, 1, 626.909f);  // fy
        cameraMatrix.put(0, 2, 426.007f);  // cx
        cameraMatrix.put(1, 2, 236.834f);  // cy
        cameraMatrix.put(2, 2, 1.0);      // Last element in the matrix

        return cameraMatrix;
    }
}
