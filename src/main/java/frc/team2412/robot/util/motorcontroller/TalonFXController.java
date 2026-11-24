
package frc.team2412.robot.util.motorcontroller;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.PositionDutyCycle;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityDutyCycle;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.wpilibj.DriverStation;

import frc.team2412.robot.sim.PhysicsSim;

public class TalonFXController extends MotorController {

	private static final double TICKS_PER_ROTATION = 2048.0;
	private static final double FREE_SPEED_RPS = 6380.0 / 60.0;

	// Phoenix 5 used 1023 as its maximum PID output.
	private static final double P5_OUTPUT_SCALE = 1023.0;

	private final TalonFX motor;

	private TalonFXConfiguration configuration = new TalonFXConfiguration();

	private MotorControlMode mode;

	// Original Phoenix 5 PIDF values.
	// These are converted when configuring Phoenix 6.
	private double kP;
	private double kI;
	private double kD;
	private double kF;

	// Phoenix 5 voltage compensation replacement.
	private boolean voltageCompensationEnabled = false;
	private double nominalVoltage = 12.0;

	public TalonFXController(int id, MotorControlMode mode) {
		this.motor = new TalonFX(id);
		this.mode = mode;
	}

	public TalonFXController(int id) {
		this(id, MotorControlMode.PERCENT);
	}

	private void reportStatus(StatusCode status) {
		if (!status.isOK()) {
			DriverStation.reportWarning(status.toString(), false);
		}
	}

	private void applyConfiguration() {
		reportStatus(motor.getConfigurator().apply(configuration));
	}

	@Override
	public void setNeutralMode(MotorNeutralMode mode) {
		configuration.MotorOutput.NeutralMode = mode.getCTRE();

		applyConfiguration();
	}

	@Override
	public void configFactoryDefault() {
		configuration = new TalonFXConfiguration();

		kP = 0;
		kI = 0;
		kD = 0;
		kF = 0;

		voltageCompensationEnabled = false;

		applyConfiguration();
	}

	/**
	 * Converts Phoenix 5 PIDF gains into Phoenix 6 gains.
	 *
	 * The conversion depends on whether the controller is
	 * operating in position or velocity mode.
	 */
	private void configurePID() {

		double outputScale = voltageCompensationEnabled
				? nominalVoltage
				: 1.0;

		double rotationScale = TICKS_PER_ROTATION / P5_OUTPUT_SCALE;

		if (mode == MotorControlMode.POSITION) {

			configuration.Slot0.kP = kP * rotationScale * outputScale;

			configuration.Slot0.kI = kI * rotationScale * 1000.0 * outputScale;

			configuration.Slot0.kD = kD * rotationScale / 1000.0 * outputScale;

			configuration.Slot0.kV = 0.0;

		} else if (mode == MotorControlMode.VELOCITY) {

			configuration.Slot0.kP = kP * rotationScale / 10.0 * outputScale;

			configuration.Slot0.kI = kI * rotationScale * 1000.0 / 10.0 * outputScale;

			configuration.Slot0.kD = kD * rotationScale / 1000.0 / 10.0 * outputScale;

			configuration.Slot0.kV = kF * rotationScale / 10.0 * outputScale;
		}

		applyConfiguration();
	}

	@Override
	public void setPIDF(double P, double I, double D, double F) {
		this.kP = P;
		this.kI = I;
		this.kD = D;
		this.kF = F;

		configurePID();
	}

	@Override
	public void set(double setpoint) {
		set(setpoint, mode);
	}

	@Override
	public void set(double setpoint, MotorControlMode mode) {

		switch (mode) {

			case PERCENT:

				if (voltageCompensationEnabled) {
					motor.setVoltage(setpoint * nominalVoltage);
				} else {
					reportStatus(
							motor.setControl(new DutyCycleOut(setpoint)));
				}

				break;

			case POSITION:

				if (voltageCompensationEnabled) {
					reportStatus(
							motor.setControl(
									new PositionVoltage(setpoint).withSlot(0)));
				} else {
					reportStatus(
							motor.setControl(
									new PositionDutyCycle(setpoint).withSlot(0)));
				}

				break;

			case VELOCITY:

				if (voltageCompensationEnabled) {
					reportStatus(
							motor.setControl(
									new VelocityVoltage(setpoint).withSlot(0)));
				} else {
					reportStatus(
							motor.setControl(
									new VelocityDutyCycle(setpoint).withSlot(0)));
				}

				break;

			case VOLTAGE:

				motor.setVoltage(setpoint);

				break;

			default:
				throw new IllegalArgumentException(
						"Unsupported TalonFX control mode: " + mode);
		}
	}

	@Override
	public void stop() {
		motor.stopMotor();
	}

	@Override
	public void setIntegratedEncoderPosition(double position) {
		reportStatus(motor.setPosition(position));
	}

	@Override
	public double getIntegratedEncoderPosition() {
		return motor.getPosition().getValueAsDouble();
	}

	@Override
	public void setControlMode(MotorControlMode mode) {
		this.mode = mode;

		// Recalculate gains if switching between position
		// and velocity control.
		configurePID();
	}

	// The TalonFX has an integrated rotor sensor.
	@Override
	public void useIntegratedEncoder() {
		// No configuration required in Phoenix 6.
	}

	@Override
	public void setInverted(boolean inverted) {

		configuration.MotorOutput.Inverted = inverted
				? InvertedValue.Clockwise_Positive
				: InvertedValue.CounterClockwise_Positive;

		applyConfiguration();
	}

	@Override
	public void setNominalVoltage(double voltage) {

		this.nominalVoltage = voltage;
		this.voltageCompensationEnabled = true;

		configurePID();
	}

	@Override
	public void configureOptimization() {
		// Nothing required for TalonFX.
	}

	@Override
	public void setAverageDepth(int depth) {
		// No direct equivalent in Phoenix 6.
	}

	@Override
	public double getVelocity() {
		// Phoenix 6 returns rotations per second.
		return motor.getVelocity().getValueAsDouble();
	}

	@Override
	public double getPercentOutput() {
		return motor.getDutyCycle().getValueAsDouble();
	}

	@Override
	public double getCurrentOutput() {
		return motor.getStatorCurrent().getValueAsDouble();
	}

	@Override
	public void configCurrentLimit(int limit) {

		configuration.CurrentLimits.StatorCurrentLimitEnable = true;
		configuration.CurrentLimits.StatorCurrentLimit = limit;

		applyConfiguration();
	}

	@Override
	public double getFreeSpeedRPS() {
		return FREE_SPEED_RPS;
	}

	@Override
	public void setMeasurementPeriod(int periodMS) {
		// Phoenix 6 uses status signal update frequencies.
		// This is not directly equivalent to the old
		// Phoenix 5 measurement-period setting.
	}

	@Override
	public void flashMotor() {
		// No Phoenix 5-style burnFlash() call in Phoenix 6.
		// Configuration is applied through the configurator.
	}

	@Override
	public void simulationConfig(PhysicsSim sim) {
		// TODO: Port PhysicsSim to Phoenix 6 TalonFXSimState.
	}
}
