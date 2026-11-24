
package frc.team2412.robot.sim;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.sim.SparkMaxSim;

import java.util.ArrayList;

public class PhysicsSim {

	private static final double DEFAULT_SIM_PERIOD = 0.02;

	// Default mechanism parameters for the simple addSparkMax overload.
	private static final double DEFAULT_GEARING = 1.0;
	private static final double DEFAULT_MOI = 0.001;

	/**
	 * Returns a random number between min and max, with values
	 * near either endpoint having a higher probability.
	 *
	 * @param min Minimum value.
	 * @param max Maximum value.
	 * @return Random value between min and max.
	 */
	public static double random(double min, double max) {
		return (max + min) / 2.0
				+ (max - min) / 2.0
						* Math.sin(Math.random() * 2.0 * Math.PI);
	}

	/**
	 * Returns a random number between 0 and max.
	 *
	 * @param max Maximum value.
	 * @return Random value between 0 and max.
	 */
	public static double random(double max) {
		return random(0, max);
	}

	// Singleton
	private static final PhysicsSim instance = new PhysicsSim();

	public static PhysicsSim getInstance() {
		return instance;
	}

	private final ArrayList<SimProfile> simProfiles = new ArrayList<>();

	private final ArrayList<SparkMaxPhysicsProfile> sparkMaxProfiles = new ArrayList<>();

	private double previousTimestamp = Double.NaN;

	/**
	 * Simulation wrapper for a REV Spark MAX.
	 *
	 * Uses WPILib DCMotorSim to calculate motor physics,
	 * then passes the calculated velocity to REV SparkMaxSim.
	 */
	private static class SparkMaxPhysicsProfile {

		private final SparkMaxSim sparkSim;
		private final DCMotorSim motorSim;
		private final double gearing;

		SparkMaxPhysicsProfile(
				SparkMax spark,
				DCMotor motor,
				double gearing,
				double moi) {

			this.sparkSim = new SparkMaxSim(spark, motor);
			this.gearing = gearing;

			this.motorSim = new DCMotorSim(
					LinearSystemId.createDCMotorSystem(
							motor,
							moi,
							gearing),
					motor);
		}

		void run(double dt) {

			double busVoltage = RobotController.getBatteryVoltage();

			// Get voltage applied by the Spark MAX.
			double appliedOutput = sparkSim.getAppliedOutput();

			double motorVoltage = appliedOutput * busVoltage;

			// Update the physical motor model.
			motorSim.setInputVoltage(motorVoltage);
			motorSim.update(dt);

			// DCMotorSim returns mechanism velocity.
			// Convert back to motor-side RPM for SparkMaxSim.
			double motorVelocityRPM = motorSim.getAngularVelocityRPM() * gearing;

			// Update REV's internal simulation.
			sparkSim.iterate(
					motorVelocityRPM,
					busVoltage,
					dt);
		}
	}

	/**
	 * Adds a TalonFX controller to the simulator.
	 *
	 * @param falcon          TalonFX device.
	 * @param accelToFullTime Time to reach full velocity (seconds).
	 * @param fullVel         Maximum velocity (rotations per second).
	 */
	public void addTalonFX(
			TalonFX falcon,
			double accelToFullTime,
			double fullVel) {

		addTalonFX(falcon, accelToFullTime, fullVel, false);
	}

	/**
	 * Adds a TalonFX controller to the simulator.
	 *
	 * @param falcon          TalonFX device.
	 * @param accelToFullTime Time to reach full velocity (seconds).
	 * @param fullVel         Maximum velocity (rotations per second).
	 * @param sensorPhase     Sensor phase inversion.
	 */
	public void addTalonFX(
			TalonFX falcon,
			double accelToFullTime,
			double fullVel,
			boolean sensorPhase) {

		if (falcon != null) {
			simProfiles.add(
					new TalonFXSimProfile(
							falcon,
							accelToFullTime,
							fullVel,
							sensorPhase));
		}
	}

	/**
	 * Adds a SimProfile to the simulator.
	 *
	 * @param simProfile Simulation profile.
	 */
	public void addSimProfile(SimProfile simProfile) {
		if (simProfile != null) {
			simProfiles.add(simProfile);
		}
	}

	/**
	 * Adds a Spark MAX using a default 1:1 mechanism ratio.
	 *
	 * This is a basic simulation setup. For more accurate
	 * physics, use the overload with gearing and moment of inertia.
	 *
	 * @param spark Spark MAX device.
	 * @param motor WPILib motor model.
	 */
	public void addSparkMax(SparkMax spark, DCMotor motor) {
		addSparkMax(
				spark,
				motor,
				DEFAULT_GEARING,
				DEFAULT_MOI);
	}

	/**
	 * Adds a Spark MAX with a specified mechanism model.
	 *
	 * @param spark   Spark MAX device.
	 * @param motor   WPILib motor model.
	 * @param gearing Motor-to-mechanism reduction.
	 * @param moi     Mechanism moment of inertia (kg m^2).
	 */
	public void addSparkMax(
			SparkMax spark,
			DCMotor motor,
			double gearing,
			double moi) {

		if (spark == null || motor == null) {
			return;
		}

		if (gearing <= 0 || moi <= 0) {
			throw new IllegalArgumentException(
					"Gearing and moment of inertia must be positive.");
		}

		sparkMaxProfiles.add(
				new SparkMaxPhysicsProfile(
						spark,
						motor,
						gearing,
						moi));
	}

	/**
	 * Calculates the time between simulation updates.
	 */
	private double getSimulationPeriod() {

		double now = Timer.getFPGATimestamp();

		if (Double.isNaN(previousTimestamp)) {
			previousTimestamp = now;
			return DEFAULT_SIM_PERIOD;
		}

		double dt = now - previousTimestamp;
		previousTimestamp = now;

		// Protect against unusually large or invalid time steps.
		if (!Double.isFinite(dt) || dt <= 0 || dt > 0.1) {
			return DEFAULT_SIM_PERIOD;
		}

		return dt;
	}

	/** Runs the simulator. */
	public void run() {

		double dt = getSimulationPeriod();

		// Run CTRE and custom simulation profiles.
		for (SimProfile simProfile : simProfiles) {
			simProfile.run();
		}

		// Run REV Spark MAX simulations.
		for (SparkMaxPhysicsProfile profile : sparkMaxProfiles) {
			profile.run(dt);
		}
	}
}
