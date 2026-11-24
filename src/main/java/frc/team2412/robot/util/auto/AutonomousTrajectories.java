package frc.team2412.robot.util.auto;

import static frc.team2412.robot.commands.arm.SetWristCommand.WristPosition.WRIST_PRESCORE;
import static frc.team2412.robot.subsystems.ArmSubsystem.ArmConstants.PositionType.*;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.team2412.robot.Robot;
import frc.team2412.robot.Subsystems;
import frc.team2412.robot.commands.arm.SetFullArmCommand;
import frc.team2412.robot.commands.arm.SetWristAngleCommand;
import frc.team2412.robot.commands.arm.SetWristCommand;
import frc.team2412.robot.commands.arm.SetWristCommand.WristPosition;
import frc.team2412.robot.commands.autonomous.AutoBalanceCommand;
import frc.team2412.robot.commands.intake.IntakeSetFastOutCommand;
import frc.team2412.robot.commands.intake.IntakeSetInCommand;
import frc.team2412.robot.commands.intake.IntakeSetOutCommand;
import java.util.function.Supplier;

public class AutonomousTrajectories {

	private static Subsystems s() {
		return Robot.getInstance().subsystems;
	}

	/**
	 * Registers every command PathPlanner autos/paths can reference by name. This
	 * replaces the old
	 * per-call eventMap. Call it ONCE in robotInit, after the subsystems exist and
	 * before any autos
	 * are built (see Robot.robotInit).
	 */
	public static void registerNamedCommands() {
		register("AutoBalance", () -> new AutoBalanceCommand(s().drivebaseSubsystem));

		if (s().intakeSubsystem != null && s().armSubsystem != null) {
			register("ScoreBottom", AutonomousTrajectories::scoreBottom);
			register("ScoreHigh", AutonomousTrajectories::scoreHigh);

			register("WristRetract", () -> new SetWristCommand(s().armSubsystem, WristPosition.WRIST_RETRACT));
			register("WristPrescore", () -> new SetWristCommand(s().armSubsystem, WristPosition.WRIST_PRESCORE));
			register("WristScore", () -> new SetWristCommand(s().armSubsystem, WristPosition.WRIST_SCORE));
			register("WristShoot", () -> new SetWristAngleCommand(s().armSubsystem, 0.34));
			register("IntakeOut", () -> new IntakeSetOutCommand(s().intakeSubsystem).withTimeout(0.5));
			register(
					"IntakeFastOut", () -> new IntakeSetFastOutCommand(s().intakeSubsystem).withTimeout(0.1));
			register("IntakeIn", () -> new IntakeSetInCommand(s().intakeSubsystem).withTimeout(0.2));
			register(
					"ArmHigh", () -> new SetFullArmCommand(s().armSubsystem, ARM_HIGH_POSITION, WRIST_PRESCORE));
			register(
					"ArmLow", () -> new SetFullArmCommand(s().armSubsystem, ARM_LOW_POSITION, WRIST_PRESCORE));
			register(
					"ArmMid",
					() -> new SetFullArmCommand(s().armSubsystem, ARM_MIDDLE_POSITION, WRIST_PRESCORE));
			register(
					"ArmSubstation",
					() -> new SetFullArmCommand(s().armSubsystem, ARM_SUBSTATION_POSITION, WRIST_PRESCORE));
			register(
					"Stow",
					() -> new SetFullArmCommand(
							s().armSubsystem, ARM_LOW_POSITION, WristPosition.WRIST_RETRACT, 0.5));
			register("Wait", () -> new WaitCommand(0.5));
		}
	}

	/**
	 * Registers a named command. Each use inside an auto gets a FRESH command
	 * instance (via
	 * deferredProxy), because a command that has been added to a group can't be
	 * reused elsewhere.
	 * The old code shared single instances between the event map and the composed
	 * commands.
	 */
	private static void register(String name, Supplier<Command> factory) {
		NamedCommands.registerCommand(name, Commands.deferredProxy(factory));
	}

	private static Command scoreBottom() {
		return new SequentialCommandGroup(
				new IntakeSetInCommand(s().intakeSubsystem).withTimeout(0.2),
				new SetWristCommand(s().armSubsystem, WristPosition.WRIST_PRESCORE),
				// NOTE: the old code did intakeOut.withTimeout(1.5) on a command that already
				// had a
				// 0.5 s timeout, so it effectively ran for 0.5 s. Behavior is kept; change to
				// 1.5 here
				// if 1.5 s was the intent.
				new IntakeSetOutCommand(s().intakeSubsystem).withTimeout(0.5),
				new SetWristCommand(s().armSubsystem, WristPosition.WRIST_RETRACT));
	}

	private static Command scoreHigh() {
		return new SequentialCommandGroup(
				new SetFullArmCommand(s().armSubsystem, ARM_HIGH_POSITION, WristPosition.WRIST_SCORE),
				new WaitCommand(0.2),
				new SetFullArmCommand(
						s().armSubsystem, ARM_SUBSTATION_POSITION, WristPosition.WRIST_PRESCORE),
				new WaitCommand(0.3),
				new IntakeSetOutCommand(s().intakeSubsystem).withTimeout(0.1));
	}

	/**
	 * Builds the PathPlanner auto with the given name (an .auto file in
	 * deploy/pathplanner/autos).
	 * Replaces PathPlanner.loadPathGroup + SwerveAutoBuilder.fullAuto.
	 */
	public static Command getAutoPathByName(String name) {
		if (!AutoBuilder.isConfigured()) {
			// e.g. no drivebase on this robot
			return Commands.none();
		}
		return AutoBuilder.buildAuto(name);
	}
}