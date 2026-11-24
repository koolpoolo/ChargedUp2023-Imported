
package frc.team2412.robot.sim;

import static frc.team2412.robot.sim.PhysicsSim.random;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;

public class TalonFXSimProfile extends SimProfile {

	public static class TalonFXConstants {
		// Falcon 500 specifications
		public static final double FREE_SPEED_RPM = 6380.0;
		public static final double FREE_SPEED_RPS = FREE_SPEED_RPM / 60.0;
		public static final double STALL_CURRENT = 257.0;
	}

	private final TalonFXSimState falconSimState;

	private final double accelToFullTime;
	private final double fullVelRPS;
	private final boolean sensorPhase;

	private double velRPS = 0.0;
	private double rotorPositionRotations = 0.0;
	private double supplyVoltage = 12.0;

	/**
	 * Creates a new simulation profile for a TalonFX.
	 *
	 * @param falcon          The TalonFX device.
	 * @param accelToFullTime Time to accelerate from 0 to full speed (seconds).
	 * @param fullVelRPS      Maximum motor velocity (rotations per second).
	 * @param sensorPhase     Whether to invert the simulated sensor direction.
	 */
	public TalonFXSimProfile(
			TalonFX falcon,
			double accelToFullTime,
			double fullVelRPS,
			boolean sensorPhase) {

		this.falconSimState = falcon.getSimState();
		this.accelToFullTime = accelToFullTime;
		this.fullVelRPS = fullVelRPS;
		this.sensorPhase = sensorPhase;

		if (accelToFullTime <= 0 || fullVelRPS < 0) {
			throw new IllegalArgumentException(
					"Acceleration time must be positive and maximum velocity cannot be negative.");
		}
	}

	@Override
	public void run() {

		// Simulation period in milliseconds.
		final double periodMS = getPeriod();

		// Convert milliseconds to seconds.
		final double dt = periodMS / 1000.0;

		// Maximum velocity change per simulation cycle.
		final double accelAmount = (fullVelRPS / accelToFullTime) * dt;

		// Get the motor's applied voltage.
		double outputPercentage = falconSimState.getMotorVoltage() / supplyVoltage;

		if (sensorPhase) {
			outputPercentage *= -1.0;
		}

		// Keep the simulated motor output within its physical range.
		outputPercentage = Math.max(
				-1.0,
				Math.min(1.0, outputPercentage));

		// Calculate theoretical velocity with slight randomness.
		double theoreticalVel = outputPercentage * fullVelRPS * random(0.95, 1.05);

		// Simulate motor acceleration and load.
		if (theoreticalVel > velRPS + accelAmount) {

			velRPS += accelAmount;

		} else if (theoreticalVel < velRPS - accelAmount) {

			velRPS -= accelAmount;

		} else {

			velRPS += 0.9 * (theoreticalVel - velRPS);
		}

		// Update rotor position.
		// RPS * seconds = rotations.
		rotorPositionRotations += velRPS * dt;

		// Update Phoenix 6 simulation inputs.
		falconSimState.setRawRotorPosition(rotorPositionRotations);
		falconSimState.setRotorVelocity(velRPS);

		// Simulate battery voltage sag.
		double voltageDrop = outputPercentage * outputPercentage
				* 0.75
				* random(0.95, 1.05);

		supplyVoltage = Math.max(4.0, 12.0 - voltageDrop);

		// Phoenix 6 automatically calculates simulated motor current.
		falconSimState.setSupplyVoltage(supplyVoltage);
	}
}
