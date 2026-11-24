package frc.team2412.robot.sim;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/**
 * Simulation profile for a SparkMax.
 *
 * <p>
 * Using PhysicsSim.addSparkMax() is recommended over manually creating sim
 * profiles and adding
 * them to the sim.
 *
 * <p>
 * REVPhysicsSim was removed from REVLib, so this now wraps REVLib's SparkMaxSim
 * and drives it
 * from a WPILib DCMotorSim (an unloaded motor) every time run() is called.
 */
public class SparkMaxSimProfile extends SimProfile {
	public static class SparkMaxConstants {
		// Info is from https://www.revrobotics.com/rev-21-1651/
		public static final double STALL_TORQUE = 0.97;
		public static final double FREE_SPEED_RPM = 11000;

		// Remaining NEO specs needed to build a DCMotor model
		private static final double STALL_CURRENT_AMPS = 105;
		private static final double FREE_CURRENT_AMPS = 1.8;
	}

	// Moment of inertia of the simulated (unloaded) motor, kg*m^2. A smaller value
	// makes the
	// simulated motor respond faster. Tune this if sim behavior feels too sluggish
	// or too snappy.
	private static final double SIMULATED_INERTIA_KG_M2 = 0.0001;

	// The robot loop period. If your SimProfile base class provides the real
	// elapsed time (like
	// CTRE's getPeriod()), you can use that here instead.
	private static final double DT_SECONDS = 0.02;

	private final SparkMaxSim sparkSim;
	private final DCMotorSim motorSim;

	public SparkMaxSimProfile(SparkMax spark, double stallTorque, double freeSpeed) {
		this(
				spark,
				new DCMotor(
						12.0,
						stallTorque,
						SparkMaxConstants.STALL_CURRENT_AMPS,
						SparkMaxConstants.FREE_CURRENT_AMPS,
						freeSpeed * 2.0 * Math.PI / 60.0, // RPM -> rad/s
						1));
	}

	public SparkMaxSimProfile(SparkMax spark, DCMotor motor) {
		this.sparkSim = new SparkMaxSim(spark, motor);
		this.motorSim = new DCMotorSim(
				LinearSystemId.createDCMotorSystem(motor, SIMULATED_INERTIA_KG_M2, 1.0), motor);
	}

	@Override
	public void run() {
		double busVoltage = RobotController.getBatteryVoltage();

		// What the Spark is currently commanding (duty cycle from
		// set()/setVoltage()/closed loop)
		motorSim.setInputVoltage(sparkSim.getAppliedOutput() * busVoltage);
		motorSim.update(DT_SECONDS);

		// Feed the simulated motor speed back so the Spark's encoder and closed loop
		// see it.
		sparkSim.iterate(motorSim.getAngularVelocityRPM(), busVoltage, DT_SECONDS);
	}
}