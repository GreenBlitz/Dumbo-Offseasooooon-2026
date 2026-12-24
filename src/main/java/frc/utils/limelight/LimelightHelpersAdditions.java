package frc.utils.limelight;

import org.littletonrobotics.junction.Logger;

public class LimelightHelpersAdditions {

	public static boolean getIsConnected(String limelightName) {
		var table = LimelightHelpers.getLimelightNTTable(limelightName);
		// A cached pipeline value alone cannot show whether the camera is still publishing.
		long lastUpdate = table.getEntry("hb").getLastChange();
		if (lastUpdate == 0) {
			lastUpdate = table.getEntry("getpipe").getLastChange();
		}
		return table.containsKey("getpipe") && lastUpdate > 0 && Logger.getTimestamp() - lastUpdate <= 500_000;
	}

	public static double getTemperatureCelsius(String limelightName) {
		return LimelightHelpers.getLimelightNTTable(limelightName).getEntry("hw").getDoubleArray(new double[] {0})[0];
	}

}
