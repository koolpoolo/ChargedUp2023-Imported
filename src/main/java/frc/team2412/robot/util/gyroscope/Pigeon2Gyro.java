package frc.team2412.robot.util.gyroscope;

import com.ctre.phoenix6.configs.Pigeon2FeaturesConfigs;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class Pigeon2Gyro extends Gyroscope {
	private final Pigeon2 pigeon;

	public Pigeon2Gyro(int id) {
		this.pigeon = new Pigeon2(id);
	}

	// Phoenix 6 getYaw()/getPitch()/getRoll() return a StatusSignal in degrees.
	// Like the Phoenix 5
	// version, yaw is continuous (it does not wrap at 360).
	@Override
	public Rotation2d getRawYaw() {
		return Rotation2d.fromDegrees(this.pigeon.getYaw().getValueAsDouble());
	}

	@Override
	public Rotation2d getRawPitch() {
		return Rotation2d.fromDegrees(this.pigeon.getPitch().getValueAsDouble());
	}

	@Override
	public Rotation2d getRawRoll() {
		return Rotation2d.fromDegrees(this.pigeon.getRoll().getValueAsDouble());
	}

	@Override
	public void startLogging() {
		// The Phoenix 6 Pigeon2 isn't a Sendable (WPI_Pigeon2 was), so publish a small
		// Gyro widget.
		// WPILib's Gyro convention is clockwise-positive, so the sign is flipped from
		// yaw.
		SmartDashboard.putData(
				"Gyro",
				builder -> {
					builder.setSmartDashboardType("Gyro");
					builder.addDoubleProperty("Value", () -> -getRawYaw().getDegrees(), null);
				});
	}

	@Override
	public void enableNoMotionCalibration() {
		setDisableNoMotionCalibration(false);
	}

	@Override
	public void disableNoMotionCalibration() {
		setDisableNoMotionCalibration(true);
	}

	private void setDisableNoMotionCalibration(boolean disabled) {
		// Applying only the features config leaves the rest of the Pigeon's
		// configuration alone.
		// Note: apply() blocks for up to its timeout (default 100 ms), which is fine
		// here.
		pigeon
				.getConfigurator()
				.apply(new Pigeon2FeaturesConfigs().withDisableNoMotionCalibration(disabled));
	}
}