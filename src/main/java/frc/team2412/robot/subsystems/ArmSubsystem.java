package frc.team2412.robot.subsystems;

import static frc.team2412.robot.Hardware.*;
import static frc.team2412.robot.subsystems.ArmSubsystem.ArmConstants.*;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.team2412.robot.Robot;
import frc.team2412.robot.sim.PhysicsSim;
import java.util.function.DoubleSupplier;

public class ArmSubsystem extends SubsystemBase {

	// CONSTANTS

	public static class ArmConstants {

		// Conversion

		public static final float ARM_MOTOR_TO_SHOULDER_ENCODER_RATIO = 75;
		public static final float WRIST_MOTOR_TO_WRIST_ENCODER_RATIO = 60.0f * 24.0f / 16.0f;
		public static final float ARM_ROTATIONS_TO_SHOULDER_ENCODER_RATIO = 4;
		public static final double SHOULDER_ENCODER_TO_ARM_POSITION_RATIO = 4 / 1;
		public static final double WRIST_ENCODER_TO_WRIST_POSITION_RATIO = 24 / 1;
		public static final double SHOULDER_TO_ELBOW_GEAR_RATIO = 64.0 / 48.0;

		// pounds/lbs
		public static final double INNER_ARM_MASS = 4.69;
		public static final double OUTER_ARM_MASS = 5.03;
		public static final double INTAKE_MASS = 5.57;

		// PID
		public static final double ARM_K_P = 4;
		public static final double ARM_K_I = 0;
		public static final double ARM_K_D = 0;

		public static final double WRIST_DEFAULT_P = 0.1;
		public static final double WRIST_DEFAULT_I = 0;
		public static final double WRIST_DEFAULT_D = 0.5;

		// Feed Forward
		public static final double ARM_K_S = 0.005;
		public static final double ARM_K_V = 0.0;
		public static final double ARM_K_A = 0.0;
		public static final double ARM_K_G = 0.1;

		public static final double WRIST_K_S = 0.1;
		public static final double WRIST_K_V = 0.0;
		public static final double WRIST_K_A = 0.0;
		public static final double WRIST_K_G = 0.1;

		// Constraints

		public static final int MIN_PERCENT_OUTPUT = -1;
		public static final int MAX_PERCENT_OUTPUT = 1;

		public static final double MAX_ARM_ANGLE = 118;
		public static final double MIN_ARM_ANGLE = 6;
		public static final double MAX_WRIST_ANGLE = 62;
		public static final double MIN_WRIST_ANGLE = 307;

		public static final float ARM_FORWARD_LIMIT = 93.8f; // motor rotations
		public static final float ARM_REVERSE_LIMIT = 2;
		public static final float WRIST_FORWARD_LIMIT = 62;
		public static final float WRIST_REVERSE_LIMIT = 2;
		public static final float WRIST_ENCODER_OFFSET = -0.22f;

		public static final double ARM_VELOCITY_TOLERANCE = 0.2;
		public static final double WRIST_VELOCITY_TOLERANCE = 0.2;

		// Trapezoid Profile
		public static final double MAX_ARM_VELOCITY = 1;
		public static final double MAX_ARM_ACCELERATION = 1;

		public static final Constraints ARM_CONSTRAINTS = new Constraints(MAX_ARM_VELOCITY, MAX_ARM_ACCELERATION);

		public static final double MAX_WRIST_VELOCITY = 0.5;
		public static final double MAX_WRIST_ACCELERATION = 0.5;

		public static final Constraints WRIST_CONSTRAINTS = new Constraints(MAX_WRIST_VELOCITY, MAX_WRIST_ACCELERATION);

		public static final double ARM_POS_ADJUST_SENSITIVITY_DEFAULT = 0.007;
		public static final double WRIST_POS_ADJUST_SENSITIVITY_DEFAULT = 0.01;

		// ENUM

		/*
		 * TODO: Prescore presets
		 *
		 * Find arm and wrist angles (see onenote page)
		 *
		 * Values are angles that correspond to specific arm positions:
		 * Arm Angle
		 * Retracted Wrist Angle
		 * Prescore Wrist Angle
		 * Scoring Wrist Angle
		 */
		public static enum PositionType {
			UNKNOWN_POSITION(0.212, 0.08, 0.46, 0.35),
			ARM_LOW_POSITION(0.212, 0.08, 0.46, 0.35),
			ARM_MIDDLE_POSITION(0.415, 0.08, 0.42, 0.5),
			ARM_HIGH_POSITION(0.6546, 0.08, 0.465, 0.473),
			ARM_SUBSTATION_POSITION(0.6, 0.08, 0.58, 0.58); // ?

			public final double armAngle;
			public final double retractedWristAngle;
			public final double prescoringWristAngle;
			public final double scoringWristAngle;

			PositionType(
					double armAngle,
					double retractedWristAngle,
					double prescoringWristAngle,
					double scoringWristAngle) {
				this.armAngle = armAngle;
				this.retractedWristAngle = retractedWristAngle;
				this.prescoringWristAngle = prescoringWristAngle;
				this.scoringWristAngle = scoringWristAngle;
			}
		}
	}

	// VARIABLES

	private PositionType currentPosition = PositionType.UNKNOWN_POSITION;
	private boolean manualOverride = false;
	private double armGoal = PositionType.UNKNOWN_POSITION.armAngle;
	private double wristGoal = PositionType.UNKNOWN_POSITION.retractedWristAngle * WRIST_MOTOR_TO_WRIST_ENCODER_RATIO;

	// Cached outputs so periodic() can publish them without stepping the profile a
	// second time
	private double lastArmPIDOutput = 0.0;
	private double lastArmFeedforward = 0.0;

	// Joysticks (for fine tune control in preset mode)

	private DoubleSupplier armPosAdjustJoystick;
	private DoubleSupplier wristPosAdjustJoystick;

	// Button to toggle coast mode
	private final DigitalInput toggleCoastButton;

	// Hardware
	private final SparkMax armMotor1;
	private final SparkMax armMotor2;
	private final SparkMax wristMotor;

	private final SparkAbsoluteEncoder elbowEncoder;
	private final SparkAbsoluteEncoder wristEncoder;

	private final ProfiledPIDController armPID;
	private final SparkClosedLoopController wristPID;

	private final ArmFeedforward wristFeedforward;

	// Dashboard keys (replaces Shuffleboard sliders)
	private static final String ARM_SENSITIVITY_KEY = "Arm/Arm Adjust Sensitivity";
	private static final String WRIST_SENSITIVITY_KEY = "Arm/Wrist Adjust Sensitivity";

	// Network Tables
	NetworkTableInstance NTInstance;
	NetworkTable NTDevices;

	BooleanPublisher buttonPressedPublisher;

	DoublePublisher shoulderPositionPublisher;
	DoublePublisher elbowPositionPublisher;
	DoublePublisher wristPositionPublisher;

	DoublePublisher armPIDPublisher;
	DoublePublisher armFeedforwardPublisher;

	DoublePublisher armGoalPublisher;
	StringPublisher armPositionPublisher;

	BooleanPublisher armManualOverridePublisher;

	DoublePublisher wristGoalPublisher;

	DoublePublisher armVoltagePublisher;
	DoublePublisher armOutputPublisher;
	DoublePublisher armCurrentPublisher;
	DoublePublisher armLastSetValuePublisher;

	// CONSTRUCTOR

	public ArmSubsystem() {
		toggleCoastButton = new DigitalInput(ARM_COAST_TOGGLE_PORT);

		armMotor1 = new SparkMax(ARM_MOTOR_1, MotorType.kBrushless);
		armMotor2 = new SparkMax(ARM_MOTOR_2, MotorType.kBrushless);
		wristMotor = new SparkMax(WRIST_MOTOR, MotorType.kBrushless);

		elbowEncoder = armMotor1.getAbsoluteEncoder();
		wristEncoder = wristMotor.getAbsoluteEncoder();

		armPID = new ProfiledPIDController(ARM_K_P, ARM_K_I, ARM_K_D, ARM_CONSTRAINTS);
		wristPID = wristMotor.getClosedLoopController();

		wristFeedforward = new ArmFeedforward(WRIST_K_S, WRIST_K_G, WRIST_K_V, WRIST_K_A);

		configMotors();

		armPID.reset(getShoulderPosition());

		// Dashboard tunables
		SmartDashboard.putNumber(ARM_SENSITIVITY_KEY, ARM_POS_ADJUST_SENSITIVITY_DEFAULT);
		SmartDashboard.putNumber(WRIST_SENSITIVITY_KEY, WRIST_POS_ADJUST_SENSITIVITY_DEFAULT);

		// Network Tables

		NTInstance = NetworkTableInstance.getDefault();

		NTDevices = NTInstance.getTable("Devices");

		buttonPressedPublisher = NTDevices.getBooleanTopic("Button pressed").publish();
		armPositionPublisher = NTDevices.getStringTopic("Position").publish();
		shoulderPositionPublisher = NTDevices.getDoubleTopic("Shoulder Pos").publish();
		elbowPositionPublisher = NTDevices.getDoubleTopic("Elbow Pos").publish();
		wristPositionPublisher = NTDevices.getDoubleTopic("Wrist Pos").publish();
		armPIDPublisher = NTDevices.getDoubleTopic("Arm PID").publish();
		armFeedforwardPublisher = NTDevices.getDoubleTopic("Arm Feedforward").publish();
		armGoalPublisher = NTDevices.getDoubleTopic("Arm Goal").publish();
		armVoltagePublisher = NTDevices.getDoubleTopic("Arm voltage").publish();
		armOutputPublisher = NTDevices.getDoubleTopic("Arm output").publish();
		armCurrentPublisher = NTDevices.getDoubleTopic("Arm current").publish();
		armLastSetValuePublisher = NTDevices.getDoubleTopic("Arm last set value").publish();
		wristGoalPublisher = NTDevices.getDoubleTopic("Wrist Goal").publish();
		armManualOverridePublisher = NTDevices.getBooleanTopic("Manual Override").publish();

		buttonPressedPublisher.set(isIdleModeTogglePressed());
		shoulderPositionPublisher.set(0.0);
		elbowPositionPublisher.set(0.0);
		wristPositionPublisher.set(0.0);
		armGoalPublisher.set(0.0);
		armPIDPublisher.set(0.0);
		armFeedforwardPublisher.set(0.0);
		armVoltagePublisher.set(0.0);
		armOutputPublisher.set(0.0);
		armCurrentPublisher.set(0.0);
		armLastSetValuePublisher.set(0.0);
	}

	// METHODS

	public void configMotors() {
		// --- Arm leader ---
		SparkMaxConfig armConfig1 = new SparkMaxConfig();
		armConfig1
				.inverted(false)
				.smartCurrentLimit(20)
				.idleMode(IdleMode.kBrake);
		armConfig1.softLimit
				.forwardSoftLimit(ARM_FORWARD_LIMIT)
				.forwardSoftLimitEnabled(true)
				.reverseSoftLimit(ARM_REVERSE_LIMIT)
				.reverseSoftLimitEnabled(true);
		armConfig1.absoluteEncoder.inverted(true);
		// Old kStatus5 (absolute encoder frame) -> absolute encoder position period
		armConfig1.signals.absoluteEncoderPositionPeriodMs(10);

		// --- Arm follower (opposite direction of leader) ---
		SparkMaxConfig armConfig2 = new SparkMaxConfig();
		armConfig2.smartCurrentLimit(20).idleMode(IdleMode.kBrake).follow(armMotor1, true);

		// --- Wrist ---
		SparkMaxConfig wristConfig = new SparkMaxConfig();
		wristConfig
				.inverted(false)
				.smartCurrentLimit(25)
				.idleMode(IdleMode.kBrake);
		wristConfig.softLimit
				.forwardSoftLimit(WRIST_FORWARD_LIMIT)
				.forwardSoftLimitEnabled(true)
				.reverseSoftLimit(WRIST_REVERSE_LIMIT)
				.reverseSoftLimitEnabled(true);
		wristConfig.absoluteEncoder.inverted(true).zeroOffset(0);
		wristConfig.closedLoop
				.feedbackSensor(FeedbackSensor.kPrimaryEncoder)
				.pid(WRIST_DEFAULT_P, WRIST_DEFAULT_I, WRIST_DEFAULT_D);

		// Reset + persist replaces the old restoreFactoryDefaults()/burnFlash() calls
		armMotor1.configure(armConfig1, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
		armMotor2.configure(armConfig2, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
		wristMotor.configure(wristConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

		// Relative encoder positions must be set AFTER configure (a reset would wipe
		// them)
		armMotor1.getEncoder().setPosition(0);
		wristMotor.getEncoder().setPosition(getWristPosition() * WRIST_MOTOR_TO_WRIST_ENCODER_RATIO);
	}

	public void setCoast() {
		setIdleMode(IdleMode.kCoast);
	}

	public void setBrake() {
		setIdleMode(IdleMode.kBrake);
	}

	private void setIdleMode(IdleMode mode) {
		SparkMaxConfig config = new SparkMaxConfig();
		config.idleMode(mode);
		// Don't reset or persist: this is a temporary runtime change
		armMotor1.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
		armMotor2.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
		wristMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
	}

	public boolean isIdleModeTogglePressed() {
		return toggleCoastButton.get();
	}

	public void setPresetAdjustJoysticks(
			DoubleSupplier armPosAdjustJoystick, DoubleSupplier wristPosAdjustJoystick) {
		this.armPosAdjustJoystick = armPosAdjustJoystick;
		this.wristPosAdjustJoystick = wristPosAdjustJoystick;
	}

	/**
	 * Sets Arm Manual Override to be on or off.
	 *
	 * @param override the value to set Manual Override as.
	 */
	public void setManualOverride(boolean override) {
		manualOverride = override;
	}

	public void setWristPID(double p, double i, double d) {
		SparkMaxConfig config = new SparkMaxConfig();
		config.closedLoop.pid(p, i, d);
		wristMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
	}

	public void simInit(PhysicsSim sim) {
		// TODO: The old PhysicsSim/SparkMaxSimProfile took CANSparkMax, which no longer
		// exists.
		// REVLib's built-in simulation replaces it, e.g.:
		//
		// SparkMaxSim armSim = new SparkMaxSim(armMotor1, DCMotor.getNEO(1));
		// SparkMaxSim wristSim = new SparkMaxSim(wristMotor, DCMotor.getNEO(1));
		//
		// and then update them (setMotorCurrent / iterate) from your
		// simulationPeriodic().
	}

	/**
	 * Sets the arm motor's output.
	 *
	 * @param percentOutput a value between 0-1.
	 */
	public void setArmMotor(double percentOutput) {
		percentOutput = MathUtil.clamp(MAX_ARM_VELOCITY * percentOutput, MIN_PERCENT_OUTPUT, MAX_PERCENT_OUTPUT);
		armMotor1.set(percentOutput);
		armLastSetValuePublisher.set(percentOutput);
	}

	/**
	 * Sets the wrist motor's output.
	 *
	 * @param percentOutput a value between 0-1.
	 */
	public void setWristMotor(double percentOutput) {
		percentOutput = MathUtil.clamp(MAX_WRIST_VELOCITY * percentOutput, MIN_PERCENT_OUTPUT, MAX_PERCENT_OUTPUT);
		// setReference() was deprecated in REVLib 2026 in favor of setSetpoint()
		wristPID.setSetpoint(percentOutput, ControlType.kDutyCycle, ClosedLoopSlot.kSlot0);
	}

	public void resetToLow() {
		setPosition(PositionType.ARM_LOW_POSITION);
		setArmGoal(PositionType.ARM_LOW_POSITION.armAngle);
		setWristGoal(PositionType.ARM_LOW_POSITION.retractedWristAngle);
		updateArmMotorOutput();
		updateWristMotorOutput();
	}

	/**
	 * Sets current position of the arm. Used for condition checking, nothing really
	 * else.
	 */
	public void setPosition(PositionType position) {
		currentPosition = position;
	}

	/**
	 * Sets goal for arm PID.
	 *
	 * @param targetPos Measured in encoder rotations.
	 */
	public void setArmGoal(double targetPos) {
		armPID.setGoal(targetPos);
	}

	/**
	 * Sets goal for wrist PID.
	 *
	 * @param targetPos Measured in encoder rotations.
	 */
	public void setWristGoal(double targetPos) {
		wristGoal = targetPos * WRIST_MOTOR_TO_WRIST_ENCODER_RATIO;
		wristPID.setSetpoint(
				wristGoal,
				ControlType.kPosition,
				ClosedLoopSlot.kSlot0,
				calculateWristFeedforward(),
				ArbFFUnits.kVoltage);
	}

	/**
	 * Uses the current target/goal of Arm PID in order to calculate output for the
	 * arm motors.
	 *
	 * <p>
	 * NOTE: ProfiledPIDController.calculate() advances the motion profile, so call
	 * this once per
	 * loop (updateArmMotorOutput does).
	 *
	 * @return The calculated Arm PID output.
	 */
	public double calculateArmPID() {
		return armPID.calculate(getElbowPosition(), armPID.getGoal());
	}

	/**
	 * Calculates the arm's feedforward using the calculated angle towards center of
	 * mass.
	 *
	 * @return The calculated feedforward.
	 */
	public double calculateArmFeedforward() {
		// The values below are from our maximum and minimum elbow positions line of
		// best fit for feed
		// forward values
		// -0.111639604 0.064541504
		double elbowPosition = getElbowPosition();

		// TODO: Operator precedence here is carried over unchanged from the original:
		// the kS term is
		// inside the comparison, not added to the result. Probably not what was
		// intended.
		return ((ARM_K_S * Math.signum(armGoal - elbowPosition) + elbowPosition) <= 0.48)
				? 0.0
				: (elbowPosition * -0.111639604 + 0.064541504);
	}

	/**
	 * Calculates the wrist's feedforward (volts) from the angle of the wrist
	 * relative to horizontal.
	 *
	 * @return The calculated feedforward.
	 */
	public double calculateWristFeedforward() {
		return wristFeedforward.calculate(
				getShoulderPosition() - getElbowPosition() + getWristPosition(), 0);
	}

	/**
	 * Gets current state or position of Arm Subsystem, used for extracting data
	 * from arm enum data
	 *
	 * @return The current position of the arm.
	 */
	public PositionType getPosition() {
		return currentPosition;
	}

	/**
	 * Gets the current shoulder encoder position.
	 *
	 * @return Current shoulder encoder position
	 */
	public double getShoulderPosition() {
		return getElbowPosition() / SHOULDER_TO_ELBOW_GEAR_RATIO;
	}

	/**
	 * Gets the current elbow encoder position.
	 *
	 * @return Current elbow encoder position
	 */
	public double getElbowPosition() {
		return elbowEncoder.getPosition();
	}

	/**
	 * Gets the current wrist encoder position.
	 *
	 * @return Current wrist encoder position
	 */
	public double getWristPosition() {
		return Math.max(wristEncoder.getPosition() + WRIST_ENCODER_OFFSET, 0);
	}

	/**
	 * Converts the percentOutput into volts
	 *
	 * @param percentOutput The percentOutput to convert into volts with
	 * @return percentOutput in volts;
	 */
	public double convertToVolts(double percentOutput) {
		return percentOutput * Robot.getInstance().getVoltage();
	}

	public double rotationsToRadians(double rotations) {
		return rotations * 2 * Math.PI;
	}

	/**
	 * Returns whether or not arm/wrist manual override is on.
	 *
	 * @return If manual override is on.
	 */
	public boolean getManualOverride() {
		return manualOverride;
	}

	public boolean isArmNearGoal(double nearValue) {
		return Math.abs(getElbowPosition() - armPID.getGoal().position) <= nearValue;
	}

	/** Updates the arm motor's output based off of the arm's goal */
	public void updateArmMotorOutput() {
		lastArmPIDOutput = calculateArmPID();
		lastArmFeedforward = calculateArmFeedforward();

		double percentOutput = MathUtil.clamp(
				lastArmPIDOutput + lastArmFeedforward, MIN_PERCENT_OUTPUT, MAX_PERCENT_OUTPUT);
		double voltage = convertToVolts(percentOutput);

		armMotor1.setVoltage(voltage);
	}

	/** Updates the wrist motor's output based off of the wrist's goal */
	public void updateWristMotorOutput() {
		wristPID.setSetpoint(
				wristGoal,
				ControlType.kPosition,
				ClosedLoopSlot.kSlot0,
				calculateWristFeedforward(),
				ArbFFUnits.kVoltage);
	}

	@Override
	public void periodic() {
		// Periodic Arm movement for Preset Angle Control
		if (!manualOverride && armPosAdjustJoystick != null && wristPosAdjustJoystick != null) {
			// fine tune adjust presets
			double armPosAdjust = -MathUtil.applyDeadband(armPosAdjustJoystick.getAsDouble(), 0.05)
					* SmartDashboard.getNumber(ARM_SENSITIVITY_KEY, ARM_POS_ADJUST_SENSITIVITY_DEFAULT);
			double wristPosAdjust = MathUtil.applyDeadband(wristPosAdjustJoystick.getAsDouble(), 0.05)
					* SmartDashboard.getNumber(
							WRIST_SENSITIVITY_KEY, WRIST_POS_ADJUST_SENSITIVITY_DEFAULT);

			setArmGoal(armPID.getGoal().position + armPosAdjust);
			setWristGoal((wristGoal / WRIST_MOTOR_TO_WRIST_ENCODER_RATIO) + wristPosAdjust);
		}
		if (!manualOverride && !currentPosition.equals(PositionType.UNKNOWN_POSITION)) {
			updateArmMotorOutput();
			updateWristMotorOutput();
		}

		// Network Tables

		buttonPressedPublisher.set(isIdleModeTogglePressed());

		shoulderPositionPublisher.set(getShoulderPosition());
		elbowPositionPublisher.set(getElbowPosition());
		wristPositionPublisher.set(getWristPosition());

		armGoalPublisher.set(armPID.getGoal().position);
		wristGoalPublisher.set(wristGoal / WRIST_MOTOR_TO_WRIST_ENCODER_RATIO);

		armPIDPublisher.set(lastArmPIDOutput);
		armFeedforwardPublisher.set(lastArmFeedforward);

		armPositionPublisher.set(currentPosition.toString());
		armManualOverridePublisher.set(manualOverride);

		armVoltagePublisher.set(armMotor1.getAppliedOutput() * armMotor1.getBusVoltage());
		armOutputPublisher.set(armMotor1.getAppliedOutput());
		armCurrentPublisher.set(armMotor1.getOutputCurrent());
	}
}