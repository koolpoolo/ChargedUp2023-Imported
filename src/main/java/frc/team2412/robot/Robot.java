package frc.team2412.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.*;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;
import edu.wpi.first.wpilibj.livewindow.LiveWindow;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.team2412.robot.commands.intake.IntakeDefaultCommand;
import frc.team2412.robot.sim.PhysicsSim;
import frc.team2412.robot.util.DriveStateNtLogger;
import frc.team2412.robot.util.DriveStateSignalLogger;
import frc.team2412.robot.util.MACAddress;
import frc.team2412.robot.util.auto.AutonomousChooser;
import frc.team2412.robot.util.auto.AutonomousTrajectories;
import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.Optional;

public class Robot extends TimedRobot {
	/** Singleton Stuff */
	private static Robot instance = null;

	enum RobotType {
		COMPETITION,
		DRIVEBASE;
	}

	public static Robot getInstance() {
		if (instance == null)
			instance = new Robot();
		return instance;
	}

	private final PowerDistribution PDP;

	public Controls controls;
	public Subsystems subsystems;

	private final RobotType robotType;
	public final Field2d field = new Field2d();
	public AutonomousChooser autonomousChooser;
	private DriveStateNtLogger driveBaseSim;
	private DriveStateSignalLogger logger;

	protected Robot(RobotType type) {
		instance = this;
		PDP = new PowerDistribution(Hardware.PDP_ID, ModuleType.kRev);
		robotType = type;

	}

	public double getVoltage() {
		return PDP.getVoltage();
	}

	protected Robot() {
		this(getTypeFromAddress());
	}

	public static final MACAddress COMPETITION_ADDRESS = MACAddress.of(0x33, 0x9d, 0xd1);
	public static final MACAddress PRACTICE_ADDRESS = MACAddress.of(0x28, 0x40, 0x82);

	private static RobotType getTypeFromAddress() {
		if (PRACTICE_ADDRESS.exists())
			return RobotType.DRIVEBASE;
		else
			return RobotType.COMPETITION;
	}

	@Override
	public void robotInit() {
		LiveWindow.disableAllTelemetry();
		LiveWindow.enableTelemetry(PDP);

		subsystems = new Subsystems();
		// PathPlanner's NamedCommands and AutoBuilder must be set up BEFORE any autos
		// are built, so do
		// this before creating the AutonomousChooser.
		configureAutoBuilder();
		AutonomousTrajectories.registerNamedCommands();
		autonomousChooser = new AutonomousChooser();
		controls = new Controls(subsystems);

		if (subsystems.drivebaseSubsystem != null) {
			subsystems.drivebaseSubsystem.enableNoMotionCalibration();
		}

		// Shuffleboard recording was removed; DataLogManager already records
		// NetworkTables.
		if (RobotBase.isReal()) {
			DataLogManager.start();
			DriverStation.startDataLog(DataLogManager.getLog(), true);
		}

		CommandScheduler.getInstance()
				.onCommandInitialize(
						command -> System.out.println("Command initialized: " + command.getName()));
		CommandScheduler.getInstance()
				.onCommandInterrupt(
						command -> System.out.println("Command interrupted: " + command.getName()));
		CommandScheduler.getInstance()
				.onCommandFinish(command -> System.out.println("Command finished: " + command.getName()));

		SmartDashboard.putData("Field", field);
		SmartDashboard.putData(CommandScheduler.getInstance());
		SmartDashboard.putData(subsystems.drivebaseSubsystem);
		SmartDashboard.putData(subsystems.armSubsystem);
		SmartDashboard.putData(subsystems.ledSubsystem);
		SmartDashboard.putData(subsystems.intakeSubsystem);
		SmartDashboard.putData(subsystems.visionSubsystem);
		DriverStation.silenceJoystickConnectionWarning(true);

		// PathPlannerServer was removed; PathPlanner now talks to the robot over
		// NetworkTables.

		logRobotInfo();
		logger = new DriveStateSignalLogger(subsystems.drivebaseSubsystem);
		driveBaseSim = logger.createNtLogger();

	}

	private void logRobotInfo() {
		try {
			File gitInfoFile = new File(Filesystem.getDeployDirectory(), "git-info.txt");
			System.out.println("Git info:\n" + Files.readString(gitInfoFile.toPath()));
		} catch (IOException e) {
			DriverStation.reportWarning("Could not open git info file", true);
		}
	}

	/**
	 * Replaces the old getAutoBuilder(eventMap)/SwerveAutoBuilder. Configures
	 * PathPlanner's global
	 * AutoBuilder once; afterwards use AutoBuilder.buildAuto("name") /
	 * PathPlannerAuto, and register
	 * event-map entries with NamedCommands.registerCommand("name", command).
	 */
	private void configureAutoBuilder() {
		if (subsystems.drivebaseSubsystem == null) {
			DriverStation.reportWarning("AutoBuilder not configured: no drivebase", false);
			return;
		}
		try {
			// Robot mass, MOI, module/wheel info etc. come from the PathPlanner GUI
			// settings
			// (deploy/pathplanner/settings.json). Open the project in the 2026 PathPlanner
			// app to set it.
			RobotConfig config = RobotConfig.fromGUISettings();

			AutoBuilder.configure(
					subsystems.drivebaseSubsystem::getPose, // Pose2d supplier
					subsystems.drivebaseSubsystem::resetPose, // reset odometry at the start of auto
					subsystems.drivebaseSubsystem::getRobotRelativeSpeeds, // measured robot-relative speeds
					(speeds, feedforwards) -> subsystems.drivebaseSubsystem.drive(speeds),
					new PPHolonomicDriveController(
							new PIDConstants(5.0, 0.0, 0.0), // translation error
							new PIDConstants(3.0, 0.0, 0.0)), // rotation error
					config,
					// Mirror paths for the red alliance (same as the old "true" flag)
					() -> DriverStation.getAlliance().map(a -> a == Alliance.Red).orElse(false),
					subsystems.drivebaseSubsystem // path-following commands require the drivebase
			);
		} catch (Exception e) {
			DriverStation.reportError(
					"Failed to configure PathPlanner AutoBuilder: " + e, e.getStackTrace());
			e.printStackTrace();
		}
	}

	@Override
	public void testInit() {
	}

	@Override
	public void robotPeriodic() {
		CommandScheduler.getInstance().run();
		logger.telemeterize();
		driveBaseSim.update();
	}

	@Override
	public void autonomousInit() {
		if (subsystems.armSubsystem != null) {
			// if manual arm control is enabled in auto, the arm will never move
			subsystems.armSubsystem.setManualOverride(false);
		}
		if (subsystems.intakeSubsystem != null) {
			// Command.schedule() is deprecated in 2026
			CommandScheduler.getInstance()
					.schedule(new IntakeDefaultCommand(subsystems.intakeSubsystem));
		}
		if (subsystems.drivebaseSubsystem != null) {
			subsystems.drivebaseSubsystem.setUseVisionMeasurements(false);
			// TODO: change this to not be hardcoded
			subsystems.drivebaseSubsystem.resetGyroAngleWithOrientation(Rotation2d.fromDegrees(180));
			CommandScheduler.getInstance().schedule(autonomousChooser.getAuto());
			subsystems.drivebaseSubsystem.disableNoMotionCalibration();
		}
		if (subsystems.armLedSubsystem != null) {
			subsystems.armLedSubsystem.setLEDAutonomous();
		}
		if (subsystems.visionSubsystem != null) {
			// NOTE: DriverStation.getAlliance() returns Optional<Alliance> now
			subsystems.visionSubsystem.setAlliance(DriverStation.getAlliance());
		}
		// Checks if FMS is attatched and enables joystick warning if true
		DriverStation.silenceJoystickConnectionWarning(!DriverStation.isFMSAttached());
	}

	@Override
	public void teleopInit() {
		if (subsystems.armLedSubsystem != null) {
			subsystems.armLedSubsystem.setLEDAlliance();
		}
		if (subsystems.visionSubsystem != null) {
			subsystems.visionSubsystem.setAlliance(DriverStation.getAlliance());
		}
		if (subsystems.drivebaseSubsystem != null) {
			subsystems.drivebaseSubsystem.setUseVisionMeasurements(true);
		}
	}

	@Override
	public void autonomousExit() {
		CommandScheduler.getInstance().cancelAll();
		if (subsystems.drivebaseSubsystem != null) {
			subsystems.drivebaseSubsystem.stopAllMotors();
		}
	}

	@Override
	public void teleopExit() {
		CommandScheduler.getInstance().cancelAll();
		if (subsystems.drivebaseSubsystem != null) {
			subsystems.drivebaseSubsystem.stopAllMotors();
		}
		if (subsystems.armSubsystem != null) {
			subsystems.armSubsystem.resetToLow();
		}
	}

	@Override
	public void simulationInit() {
		PhysicsSim sim = PhysicsSim.getInstance();
		if (Subsystems.SubsystemConstants.DRIVEBASE_ENABLED) {
			subsystems.drivebaseSubsystem.simInit(sim);
		}
		if (Subsystems.SubsystemConstants.ARM_ENABLED) {
			subsystems.armSubsystem.simInit(sim);
		}
	}

	@Override
	public void simulationPeriodic() {
		PhysicsSim.getInstance().run();
	}

	public RobotType getRobotType() {
		return robotType;
	}

	public boolean isCompetition() {
		return getRobotType() == RobotType.COMPETITION;
	}

	private boolean wasArmButtonPressed = false;
	private boolean isArmCoast = false;

	private Optional<Boolean> wasAlignmentCorrect = Optional.empty();

	@Override
	public void disabledInit() {
		if (subsystems.armSubsystem != null) {
			wasArmButtonPressed = subsystems.armSubsystem.isIdleModeTogglePressed();
		}
		wasAlignmentCorrect = Optional.empty();
	}

	@Override
	public void disabledPeriodic() {
		if (subsystems.armSubsystem != null) {
			boolean isArmButtonPressed = subsystems.armSubsystem.isIdleModeTogglePressed();
			if (!wasArmButtonPressed && isArmButtonPressed) {
				if (isArmCoast) {
					subsystems.armSubsystem.setBrake();
				} else {
					subsystems.armSubsystem.setCoast();
				}
				isArmCoast = !isArmCoast;
			}
			wasArmButtonPressed = isArmButtonPressed;
		}

		if ((subsystems.visionSubsystem != null) && (subsystems.armLedSubsystem != null)) {
			boolean isAlignmentCorrect = subsystems.visionSubsystem.isYawAlignedToGrid();
			if (wasAlignmentCorrect.isEmpty() || (wasAlignmentCorrect.get() != isAlignmentCorrect)) {
				if (isAlignmentCorrect) {
					subsystems.armLedSubsystem.setLEDCorrectAlignment();
				} else {
					subsystems.armLedSubsystem.setLEDIncorrectAlignment();
				}
				wasAlignmentCorrect = Optional.of(isAlignmentCorrect);
			}
		}
	}

	@Override
	public void disabledExit() {
		if (subsystems.armSubsystem != null) {
			subsystems.armSubsystem.setBrake();
		}
		isArmCoast = false;
	}
}