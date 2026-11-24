
package frc.team2412.robot;

import static frc.team2412.robot.Controls.ControlConstants.*;
import static frc.team2412.robot.commands.arm.SetWristCommand.WristPosition.*;
import static frc.team2412.robot.subsystems.ArmSubsystem.ArmConstants.PositionType.*;

import java.util.Set;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import frc.team2412.robot.commands.arm.SetFullArmCommand;
import frc.team2412.robot.commands.arm.SetWristCommand;

import frc.team2412.robot.commands.drivebase.DriveCommand;

import frc.team2412.robot.commands.intake.IntakeDefaultCommand;
import frc.team2412.robot.commands.intake.IntakeSetFastOutCommand;
import frc.team2412.robot.commands.intake.IntakeSetInCommand;
import frc.team2412.robot.commands.intake.IntakeSetOutCommand;

import frc.team2412.robot.commands.led.LEDPurpleCommand;
import frc.team2412.robot.commands.led.LEDYellowCommand;

import frc.team2412.robot.subsystems.IntakeSubsystem.IntakeConstants.GamePieceType;
import frc.team2412.robot.util.DriverAssist;

public class Controls {

	public static class ControlConstants {
		public static final int CONTROLLER_PORT = 0;

		public static final double TRIGGER_THRESHOLD = 0.5;
		public static final double FAST_WRIST_EXTEND_TOLERANCE = 0.5;
	}

	private final CommandXboxController controller;
	private final Subsystems s;

	// Selected game piece
	private GamePieceType selectedGamePiece = GamePieceType.CUBE;

	// Driver sequences
	private final Trigger scoreSequence;
	private final Trigger scoreRelease;

	private final Trigger intakeSequence;
	private final Trigger intakeTrigger;

	public Controls(Subsystems s) {

		this.s = s;

		controller = new CommandXboxController(CONTROLLER_PORT);

		// Main scoring controls
		scoreSequence = controller.leftBumper();
		scoreRelease = controller.leftTrigger(TRIGGER_THRESHOLD);

		// Intake controls
		intakeSequence = controller.rightBumper();
		intakeTrigger = controller.rightTrigger(TRIGGER_THRESHOLD);

		// Game piece selection
		controller.povLeft().onTrue(
				new InstantCommand(() -> setGamePiece(GamePieceType.CONE)));

		controller.povRight().onTrue(
				new InstantCommand(() -> setGamePiece(GamePieceType.CUBE)));

		// General robot controls
		controller.start().onTrue(
				new InstantCommand(s.drivebaseSubsystem::resetGyroAngle));

		controller.back().onTrue(
				new InstantCommand(s.drivebaseSubsystem::resetPose));

		if (Subsystems.SubsystemConstants.DRIVEBASE_ENABLED) {
			bindDrivebaseControls();
		}

		if (Subsystems.SubsystemConstants.ARM_ENABLED) {
			bindArmControls();
		}

		if (Subsystems.SubsystemConstants.INTAKE_ENABLED) {
			bindIntakeControls();
		}

		if (Subsystems.SubsystemConstants.LED_ENABLED) {
			bindLEDControls();
		}
	}

	private void setGamePiece(GamePieceType type) {
		selectedGamePiece = type;

		SmartDashboard.putString(
				"Controls/Selected Game Piece",
				type.toString());
	}

	// =====================================================
	// DRIVEBASE
	// =====================================================

	private void bindDrivebaseControls() {

		CommandScheduler.getInstance().setDefaultCommand(
				s.drivebaseSubsystem,
				new DriveCommand(
						s.drivebaseSubsystem,
						controller::getLeftY,
						controller::getLeftX,
						controller::getRightX,

						// RT is reserved for intake.
						// Use full drive speed.
						() -> 1.0));

		// X-wheel defense mode
		controller.leftStick().onTrue(
				new InstantCommand(
						s.drivebaseSubsystem::toggleXWheels));

		// Score sequence:
		// Hold LB to automatically align to the selected piece.
		scoreSequence.whileTrue(
				Commands.defer(
						() -> DriverAssist.alignRobotCommand(
								s.drivebaseSubsystem,
								selectedGamePiece),
						Set.of(s.drivebaseSubsystem)).repeatedly());
	}

	// =====================================================
	// ARM
	// =====================================================

	private void bindArmControls() {

		// Score sequence moves the wrist to prescore.
		scoreSequence.onTrue(
				new SetWristCommand(
						s.armSubsystem,
						WRIST_PRESCORE));

		// Release trigger moves the wrist to scoring position.
		scoreRelease.onTrue(
				new SetWristCommand(
						s.armSubsystem,
						WRIST_SCORE));

		// Intake sequence moves the mechanism into pickup position.
		intakeSequence.onTrue(
				new SetFullArmCommand(
						s.armSubsystem,
						ARM_LOW_POSITION,
						WRIST_PRESCORE));

		// Scoring height selection
		controller.a().onTrue(
				new SetFullArmCommand(
						s.armSubsystem,
						ARM_LOW_POSITION,
						WRIST_PRESCORE));

		controller.x().onTrue(
				new SetFullArmCommand(
						s.armSubsystem,
						ARM_MIDDLE_POSITION,
						WRIST_PRESCORE));

		controller.y().onTrue(
				new SetFullArmCommand(
						s.armSubsystem,
						ARM_HIGH_POSITION,
						WRIST_PRESCORE));

		// Substation pickup
		controller.b().onTrue(
				new SetFullArmCommand(
						s.armSubsystem,
						ARM_SUBSTATION_POSITION,
						WRIST_PRESCORE,
						FAST_WRIST_EXTEND_TOLERANCE));

		// Carry / retract
		controller.povDown().onTrue(
				new SetFullArmCommand(
						s.armSubsystem,
						ARM_LOW_POSITION,
						WRIST_RETRACT));
	}

	// =====================================================
	// INTAKE
	// =====================================================

	private void bindIntakeControls() {

		CommandScheduler.getInstance().setDefaultCommand(
				s.intakeSubsystem,
				new IntakeDefaultCommand(s.intakeSubsystem));

		// RT runs intake while held.
		intakeTrigger.whileTrue(
				new IntakeSetInCommand(s.intakeSubsystem));

		// LT releases the game piece during scoring.
		scoreRelease.onTrue(
				new IntakeSetOutCommand(s.intakeSubsystem));

		// Right stick click: fast outtake.
		controller.rightStick().onTrue(
				new IntakeSetFastOutCommand(s.intakeSubsystem));
	}

	// =====================================================
	// LEDS
	// =====================================================

	private void bindLEDControls() {

		// Automatically indicate the selected game piece
		// when the intake sequence starts.
		intakeSequence.onTrue(
				Commands.either(
						new LEDPurpleCommand(s.ledSubsystem),
						new LEDYellowCommand(s.ledSubsystem),
						() -> selectedGamePiece == GamePieceType.CUBE));
	}

}
