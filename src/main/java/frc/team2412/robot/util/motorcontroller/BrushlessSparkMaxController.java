
package frc.team2412.robot.util.motorcontroller;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.team2412.robot.sim.PhysicsSim;
import frc.team2412.robot.subsystems.DrivebaseSubsystem;

public class BrushlessSparkMaxController extends MotorController {

	private static final double FREE_SPEED_RPS = 5676.0 / 60.0;

	private final SparkMax motor;
	private final SparkClosedLoopController motorPID;
	private static final int SIM_SUBSTEPS = 20; // the real SparkMax loop runs at ~1 kHz

	private SparkMaxSim motorSim;
	private DCMotorSim motorPhysics;

	private MotorControlMode mode;

	public BrushlessSparkMaxController(int id, MotorControlMode mode) {
		this.motor = new SparkMax(id, MotorType.kBrushless);
		this.motorPID = motor.getClosedLoopController();
		this.mode = mode;

		useIntegratedEncoder();
	}

	public BrushlessSparkMaxController(int id) {
		this(id, MotorControlMode.PERCENT);
	}

	/**
	 * Applies a SparkMax configuration without resetting or persisting
	 * parameters.
	 */
	private void configure(SparkMaxConfig config) {
		REVLibError error = motor.configure(
				config,
				ResetMode.kNoResetSafeParameters,
				PersistMode.kNoPersistParameters);

		reportError(error);
	}

	private void reportError(REVLibError error) {
		if (error != REVLibError.kOk) {
			DriverStation.reportWarning(error.toString(), false);
		}
	}

	@Override
	public void setNeutralMode(MotorNeutralMode mode) {
		SparkMaxConfig config = new SparkMaxConfig();
		config.idleMode(mode.getREV());

		configure(config);
	}

	@Override
	public void configFactoryDefault() {
		SparkMaxConfig config = new SparkMaxConfig();

		// Factory-default idle mode is coast.
		config.idleMode(IdleMode.kCoast);

		REVLibError error = motor.configure(
				config,
				ResetMode.kResetSafeParameters,
				PersistMode.kNoPersistParameters);

		reportError(error);
	}

	@Override
	public void simulationInit(double inertiaKgM2) {
		DCMotor neo = DCMotor.getNEO(1);
		motorSim = new SparkMaxSim(motor, neo);
		// Modeled at the motor shaft (gearing = 1), because the SparkMax encoder is
		// motor-side
		motorPhysics = new DCMotorSim(
				LinearSystemId.createDCMotorSystem(neo, inertiaKgM2, 1.0), neo);
	}

	@Override
	public void simulationUpdate(double dt) {
		if (motorSim == null)
			return;
		double vbus = RobotController.getBatteryVoltage();
		double h = dt / SIM_SUBSTEPS;
		motorSim.setBusVoltage(vbus);
		for (int i = 0; i < SIM_SUBSTEPS; i++) {
			motorPhysics.setInputVoltage(motorSim.getAppliedOutput() * vbus);
			motorPhysics.update(h);
			motorSim.iterate(motorPhysics.getAngularVelocityRPM(), vbus, h);
		}
	}

	@Override
	public void setPIDF(double P, double I, double D, double F) {
		SparkMaxConfig config = new SparkMaxConfig();

		config.closedLoop.pid(P, I, D);

		// REVLib 2026 uses kV for velocity feedforward.
		config.closedLoop.feedForward.kV(F);

		configure(config);
	}

	@Override
	public void set(double setpoint) {
		set(setpoint, mode);
	}

	@Override
	public void set(double setpoint, MotorControlMode mode) {

		// Convert rotations per second to RPM.
		if (mode == MotorControlMode.VELOCITY) {
			setpoint *= 60.0;
		}

		if (mode == MotorControlMode.VOLTAGE) {
			motor.setVoltage(setpoint);
		} else {
			REVLibError error = motorPID.setSetpoint(
					setpoint,
					mode.getREV());

			reportError(error);
		}
	}

	@Override
	public void stop() {
		motor.stopMotor();
	}

	@Override
	public void setIntegratedEncoderPosition(double position) {
		reportError(motor.getEncoder().setPosition(position));
	}

	@Override
	public double getIntegratedEncoderPosition() {
		return motor.getEncoder().getPosition();
	}

	@Override
	public void setControlMode(MotorControlMode mode) {
		this.mode = mode;
	}

	/**
	 * Configures the feedback sensor used by the closed-loop controller.
	 */
	public void setFeedbackDevice(FeedbackSensor sensor) {
		SparkMaxConfig config = new SparkMaxConfig();

		config.closedLoop.feedbackSensor(sensor);

		configure(config);
	}

	@Override
	public void useIntegratedEncoder() {
		setFeedbackDevice(FeedbackSensor.kPrimaryEncoder);
	}

	@Override
	public void setInverted(boolean invert) {
		SparkMaxConfig config = new SparkMaxConfig();

		config.inverted(invert);

		configure(config);
	}

	@Override
	public void setNominalVoltage(double voltage) {
		SparkMaxConfig config = new SparkMaxConfig();

		config.voltageCompensation(voltage);

		configure(config);
	}

	@Override
	public void configureOptimization() {
		SparkMaxConfig config = new SparkMaxConfig();

		config.closedLoop
				.positionWrappingEnabled(true)
				.positionWrappingInputRange(
						0,
						DrivebaseSubsystem.STEER_REDUCTION);

		configure(config);
	}

	@Override
	public void setAverageDepth(int depth) {
		SparkMaxConfig config = new SparkMaxConfig();

		config.encoder.quadratureAverageDepth(depth);

		configure(config);
	}

	@Override
	public double getVelocity() {
		// Convert RPM to rotations per second.
		return motor.getEncoder().getVelocity() / 60.0;
	}

	@Override
	public double getPercentOutput() {
		return motor.getAppliedOutput();
	}

	@Override
	public double getCurrentOutput() {
		return motor.getOutputCurrent();
	}

	@Override
	public void configCurrentLimit(int limit) {
		SparkMaxConfig config = new SparkMaxConfig();

		config.smartCurrentLimit(limit);

		configure(config);
	}

	@Override
	public double getFreeSpeedRPS() {
		return FREE_SPEED_RPS;
	}

	@Override
	public void setMeasurementPeriod(int periodMS) {
		SparkMaxConfig config = new SparkMaxConfig();

		config.encoder.quadratureMeasurementPeriod(periodMS);

		configure(config);
	}

	@Override
	public void flashMotor() {
		REVLibError error = motor.configure(
				new SparkMaxConfig(),
				ResetMode.kNoResetSafeParameters,
				PersistMode.kPersistParameters);

		reportError(error);
	}

	@Override
	public void simulationConfig(PhysicsSim sim) {
		sim.addSparkMax(
				motor,
				DCMotor.getNEO(1));
	}
}
