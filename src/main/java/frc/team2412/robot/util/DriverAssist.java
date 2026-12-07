
package frc.team2412.robot.util;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

import frc.team2412.robot.subsystems.DrivebaseSubsystem;
import frc.team2412.robot.subsystems.IntakeSubsystem.IntakeConstants.GamePieceType;

import java.util.Arrays;
import java.util.List;
import java.util.Set;

public class DriverAssist {

	private static final Rotation2d ALIGNMENT_ROTATION = Rotation2d.fromDegrees(180);

	private static final PathConstraints ASSIST_CONSTRAINTS = new PathConstraints(
			4.0, // Max velocity (m/s)
			2.0, // Max acceleration (m/s^2)
			Math.toRadians(540), // Max angular velocity (rad/s)
			Math.toRadians(720) // Max angular acceleration (rad/s^2)
	);

	// Comments are relative to the driver,
	// with numbers increasing from right to left.

	private static final Pose2d[] CUBE_ALIGNMENT_POSES = {
			new Pose2d(1.90, 1.05, ALIGNMENT_ROTATION),
			new Pose2d(1.90, 2.75, ALIGNMENT_ROTATION),
			new Pose2d(1.90, 4.43, ALIGNMENT_ROTATION),
	};

	private static final Pose2d[] CONE_ALIGNMENT_POSES = {
			new Pose2d(1.80, 0.50, ALIGNMENT_ROTATION),
			new Pose2d(1.80, 1.60, ALIGNMENT_ROTATION),
			new Pose2d(1.80, 2.18, ALIGNMENT_ROTATION),
			new Pose2d(1.80, 3.30, ALIGNMENT_ROTATION),
			new Pose2d(1.80, 3.86, ALIGNMENT_ROTATION),
			new Pose2d(1.80, 5.00, ALIGNMENT_ROTATION),
	};

	private static Command alignRobot(
			DrivebaseSubsystem drivebaseSubsystem,
			GamePieceType gamePieceType) {

		if (!AutoBuilder.isConfigured()) {
			throw new IllegalStateException(
					"PathPlanner AutoBuilder has not been configured.");
		}

		// Current robot position.
		Pose2d currentPose = drivebaseSubsystem.getPose();

		// Select alignment positions based on game piece.
		List<Pose2d> alignmentPoses = gamePieceType == GamePieceType.CUBE
				? Arrays.asList(CUBE_ALIGNMENT_POSES)
				: Arrays.asList(CONE_ALIGNMENT_POSES);

		// Find the closest alignment position.
		Pose2d alignmentPose = currentPose.nearest(alignmentPoses);

		// Calculate the direction of travel.
		double deltaX = alignmentPose.getX() - currentPose.getX();

		double deltaY = alignmentPose.getY() - currentPose.getY();

		Rotation2d travelHeading = Rotation2d.fromRadians(
				Math.atan2(deltaY, deltaX));

		// Generate Bezier waypoints.
		// These rotations represent the direction of travel,
		// NOT the robot's holonomic rotation.
		List<Waypoint> waypoints = PathPlannerPath.waypointsFromPoses(
				new Pose2d(
						currentPose.getTranslation(),
						travelHeading),
				new Pose2d(
						alignmentPose.getTranslation(),
						ALIGNMENT_ROTATION));

		// Generate a new PathPlanner path.
		ChassisSpeeds robotSpeeds = drivebaseSubsystem.getRobotRelativeSpeeds();

		ChassisSpeeds fieldSpeeds = ChassisSpeeds.fromRobotRelativeSpeeds(
				robotSpeeds,
				currentPose.getRotation());

		double startingVelocity = Math.max(
				0.0,
				fieldSpeeds.vxMetersPerSecond * Math.cos(travelHeading.getRadians())
						+ fieldSpeeds.vyMetersPerSecond * Math.sin(travelHeading.getRadians()));

		PathPlannerPath alignmentPath = new PathPlannerPath(
				waypoints,
				ASSIST_CONSTRAINTS,
				new IdealStartingState(
						startingVelocity,
						currentPose.getRotation()),
				new GoalEndState(
						0.0,
						alignmentPose.getRotation()));

		// AutoBuilder handles path following,
		// drivetrain output, and alliance flipping.
		return AutoBuilder.followPath(alignmentPath);
	}

	public static Command alignRobotCommand(
			DrivebaseSubsystem drivebaseSubsystem,
			GamePieceType gamePieceType) {
		if (!AutoBuilder.isConfigured()) {
			DriverStation.reportError("AutoBuilder not configured; alignment disabled", false);
			return Commands.none();
		}

		// Defer path generation until the command is scheduled.
		// This ensures the current robot pose is used.
		return Commands.defer(
				() -> alignRobot(drivebaseSubsystem, gamePieceType),
				Set.of(drivebaseSubsystem)).withName("Driver Assist Alignment");
	}
}
