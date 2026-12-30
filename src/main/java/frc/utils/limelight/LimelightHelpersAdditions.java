package frc.utils.limelight;

import frc.utils.limelight.LimelightHelpers.RawDetection;

public class LimelightHelpersAdditions {

	public static final int RAW_DETECTION_STRIDE = 12;

	public static boolean getIsConnected(String limelightName) {
		return LimelightHelpers.getLimelightNTTable(limelightName).containsKey("getpipe");
	}

	public static double getTemperatureCelsius(String limelightName) {
		return LimelightHelpers.getLimelightNTTable(limelightName).getEntry("hw").getDoubleArray(new double[] {0})[0];
	}

	/** Decode an already timestamped rawdetections array without reading a newer publication. */
	public static RawDetection[] parseRawDetections(double[] rawDetectionArray) {
		if (rawDetectionArray.length % RAW_DETECTION_STRIDE != 0) {
			return new RawDetection[0];
		}

		int numDetections = rawDetectionArray.length / RAW_DETECTION_STRIDE;
		RawDetection[] rawDetections = new RawDetection[numDetections];

		for (int i = 0; i < numDetections; i++) {
			int baseIndex = i * RAW_DETECTION_STRIDE; // Starting index for this detection's data
			int classId = (int) rawDetectionArray[baseIndex];
			double txnc = rawDetectionArray[baseIndex + 1];
			double tync = rawDetectionArray[baseIndex + 2];
			double ta = rawDetectionArray[baseIndex + 3];
			double corner0_X = rawDetectionArray[baseIndex + 4];
			double corner0_Y = rawDetectionArray[baseIndex + 5];
			double corner1_X = rawDetectionArray[baseIndex + 6];
			double corner1_Y = rawDetectionArray[baseIndex + 7];
			double corner2_X = rawDetectionArray[baseIndex + 8];
			double corner2_Y = rawDetectionArray[baseIndex + 9];
			double corner3_X = rawDetectionArray[baseIndex + 10];
			double corner3_Y = rawDetectionArray[baseIndex + 11];

			rawDetections[i] = new RawDetection(
				classId,
				txnc,
				tync,
				ta,
				corner0_X,
				corner0_Y,
				corner1_X,
				corner1_Y,
				corner2_X,
				corner2_Y,
				corner3_X,
				corner3_Y
			);
		}

		return rawDetections;
	}

}
