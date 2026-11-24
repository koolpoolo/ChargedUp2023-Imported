package frc.team2412.robot.util.gyroscope;

import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.SerialPort.Port;

public class NavXGyro extends Gyroscope {
	private final AHRS navx;

	/**
	 * Keeps the old constructor signature so existing callers (DrivebaseSubsystem)
	 * still compile. The
	 * old AHRS(SerialPort.Port) constructor no longer exists, so the port is mapped
	 * to a NavXComType.
	 */
	public NavXGyro(Port serialPort) {
		this(toComType(serialPort));
	}

	public NavXGyro(NavXComType comType) {
		this.navx = new AHRS(comType);
	}

	private static NavXComType toComType(Port port) {
		return switch (port) {
			// The old code used the MXP serial (UART) connection. If your navX is wired for
			// SPI
			// (the navX-MXP's default, and faster), use NavXComType.kMXP_SPI instead.
			case kMXP -> NavXComType.kMXP_UART;
			case kUSB, kUSB1 -> NavXComType.kUSB1;
			case kUSB2 -> NavXComType.kUSB2;
			default -> throw new IllegalArgumentException("Unsupported navX serial port: " + port);
		};
	}

	@Override
	public Rotation2d getRawYaw() {
		return Rotation2d.fromDegrees(this.navx.getYaw());
	}

	@Override
	public Rotation2d getRawPitch() {
		return Rotation2d.fromDegrees(this.navx.getPitch());
	}

	@Override
	public Rotation2d getRawRoll() {
		return Rotation2d.fromDegrees(this.navx.getRoll());
	}

	@Override
	public void startLogging() {
		// nothing for navx
	}

	@Override
	public void disableNoMotionCalibration() {
		// nothing for navx
	}

	@Override
	public void enableNoMotionCalibration() {
		// nothing for navx
	}
}