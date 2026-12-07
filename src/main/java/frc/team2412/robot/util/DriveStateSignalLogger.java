package frc.team2412.robot.util;

import com.ctre.phoenix6.SignalLogger;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Timer;
import frc.team2412.robot.subsystems.DrivebaseSubsystem;

public class DriveStateSignalLogger {

    /**
     * Snapshot of the drivebase at one point in time. Field names match CTRE's
     * SwerveDriveState so DriveStateNtLogger reads the same way it used to.
     */
    public static class DriveState {
        public final Pose2d Pose;
        public final ChassisSpeeds Speeds;
        public final SwerveModuleState[] ModuleStates;
        public final SwerveModuleState[] ModuleTargets;
        public final SwerveModulePosition[] ModulePositions;
        public final double Timestamp;
        public final double OdometryPeriod;

        public DriveState(
                Pose2d pose,
                ChassisSpeeds speeds,
                SwerveModuleState[] moduleStates,
                SwerveModuleState[] moduleTargets,
                SwerveModulePosition[] modulePositions,
                double timestamp,
                double odometryPeriod) {
            this.Pose = pose;
            this.Speeds = speeds;
            this.ModuleStates = moduleStates;
            this.ModuleTargets = moduleTargets;
            this.ModulePositions = modulePositions;
            this.Timestamp = timestamp;
            this.OdometryPeriod = odometryPeriod;
        }
    }

    private final DrivebaseSubsystem drivebase;

    /** Latest snapshot, read by DriveStateNtLogger. */
    private volatile DriveState cachedDriveState;

    private double lastTimestamp = -1;

    private final double[] m_poseArray = new double[3];
    private final double[] m_moduleStatesArray = new double[8];
    private final double[] m_moduleTargetsArray = new double[8];

    /** Construct a telemetry object */
    public DriveStateSignalLogger(DrivebaseSubsystem drivebase) {
        this.drivebase = drivebase;
        SignalLogger.start();
    }

    /** Creates the NetworkTables logger that publishes this logger's snapshots. */
    public DriveStateNtLogger createNtLogger() {
        return new DriveStateNtLogger(this);
    }

    /**
     * Samples the drivebase, caches the snapshot for NetworkTables, and writes it
     * to SignalLogger. Call once per loop (e.g. Robot.robotPeriodic()), before
     * DriveStateNtLogger.update().
     */
    public void telemeterize() {
        double now = Timer.getFPGATimestamp();
        // Loop period stands in for CTRE's odometry period (0 on the first call)
        double period = lastTimestamp < 0 ? 0 : now - lastTimestamp;
        lastTimestamp = now;

        SwerveModuleState[] measured = drivebase.getMeasuredModuleStates();
        SwerveModuleState[] commanded = drivebase.getCurrentStates();

        // Copy the targets: DrivebaseSubsystem mutates its array in place, and it is
        // null until the first drive() call
        SwerveModuleState[] targets = new SwerveModuleState[4];
        for (int i = 0; i < 4; i++) {
            targets[i] = commanded == null
                    ? new SwerveModuleState(0, measured[i].angle)
                    : new SwerveModuleState(commanded[i].speedMetersPerSecond, commanded[i].angle);
        }

        DriveState state = new DriveState(
                drivebase.getPose(),
                DrivebaseSubsystem.kinematics.toChassisSpeeds(measured),
                measured,
                targets,
                drivebase.getModulePositions(),
                now,
                period);
        cachedDriveState = state;

        m_poseArray[0] = state.Pose.getX();
        m_poseArray[1] = state.Pose.getY();
        m_poseArray[2] = state.Pose.getRotation().getDegrees();
        for (int i = 0; i < 4; ++i) {
            m_moduleStatesArray[i * 2 + 0] = state.ModuleStates[i].angle.getRadians();
            m_moduleStatesArray[i * 2 + 1] = state.ModuleStates[i].speedMetersPerSecond;
            m_moduleTargetsArray[i * 2 + 0] = state.ModuleTargets[i].angle.getRadians();
            m_moduleTargetsArray[i * 2 + 1] = state.ModuleTargets[i].speedMetersPerSecond;
        }

        SignalLogger.writeDoubleArray("DriveState/Pose", m_poseArray);
        SignalLogger.writeDoubleArray("DriveState/ModuleStates", m_moduleStatesArray);
        SignalLogger.writeDoubleArray("DriveState/ModuleTargets", m_moduleTargetsArray);
        SignalLogger.writeDouble("DriveState/OdometryPeriod", state.OdometryPeriod, "seconds");
    }

    public DriveState returnDriveState() {
        return cachedDriveState;
    }
}