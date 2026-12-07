package frc.team2412.robot.util.motorcontroller;

import com.ctre.phoenix6.signals.ControlModeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import frc.team2412.robot.sim.PhysicsSim;

public abstract class MotorController {
	public enum MotorNeutralMode {
		COAST(NeutralModeValue.Coast, IdleMode.kCoast),
		BRAKE(NeutralModeValue.Brake, IdleMode.kBrake);

		private final NeutralModeValue ctre;
		private final IdleMode rev;

		MotorNeutralMode(NeutralModeValue ctre, IdleMode rev) {
			this.ctre = ctre;
			this.rev = rev;
		}

		public NeutralModeValue getCTRE() {
			return ctre;
		}

		public IdleMode getREV() {
			return rev;
		}
	}

	public enum MotorControlMode {
		POSITION(ControlModeValue.PositionVoltage, ControlType.kPosition),
		VELOCITY(ControlModeValue.VelocityVoltage, ControlType.kVelocity),
		// CTRE does not have a voltage control mode, we just set it with
		// motor.setVoltage()
		VOLTAGE(null, ControlType.kVoltage),
		PERCENT(ControlModeValue.DutyCycleOut, ControlType.kDutyCycle);

		private final ControlModeValue ctre;
		private final ControlType rev;

		MotorControlMode(ControlModeValue ctre, ControlType rev) {
			this.ctre = ctre;
			this.rev = rev;
		}

		public ControlModeValue getCTRE() {
			return ctre;
		}

		public ControlType getREV() {
			return rev;
		}
	}

	public abstract void setNeutralMode(MotorNeutralMode mode);

	public abstract void configFactoryDefault();

	public abstract void setPIDF(double P, double I, double D, double F);

	/**
	 * Units: rotations for position or velocity, voltage for voltage, percent for
	 * percent
	 */
	public abstract void set(double setpoint);

	/**
	 * Units: rotations for position or velocity, voltage for voltage, percent for
	 * percent
	 */
	public abstract void set(double setpoint, MotorControlMode mode);

	public abstract void stop();

	public void simulationInit(double inertiaKgM2) {
	}

	public void simulationUpdate(double dt) {
	}

	/** Units: rotations */
	public abstract void setIntegratedEncoderPosition(double position);

	/** Units: rotations */
	public abstract double getIntegratedEncoderPosition();

	public abstract void setControlMode(MotorControlMode mode);

	public abstract void useIntegratedEncoder();

	public abstract void setInverted(boolean inverted);

	public abstract void setNominalVoltage(double voltage);

	public abstract void configureOptimization();

	public abstract void setAverageDepth(int depth);

	/** Units: rotations per second */
	public abstract double getVelocity();

	public abstract double getPercentOutput();

	public abstract double getCurrentOutput();

	public abstract void configCurrentLimit(int limit);

	public abstract double getFreeSpeedRPS();

	public abstract void setMeasurementPeriod(int periodMS);

	public abstract void flashMotor();

	public abstract void simulationConfig(PhysicsSim sim);
}
