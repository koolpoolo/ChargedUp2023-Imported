package frc.team2412.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.team2412.robot.subsystems.DrivebaseSubsystem;
import frc.team2412.robot.util.DriveStateSignalLogger.DriveState;

public class DriveStateNtLogger {
        private final NetworkTableInstance inst = NetworkTableInstance.getDefault();
        private final DriveStateSignalLogger telem;
        private final double MaxSpeed = DrivebaseSubsystem.MAX_DRIVE_SPEED_METERS_PER_SEC;

        /* Robot swerve drive state */
        private final NetworkTable driveStateTable = inst.getTable("DriveState");

        private final StructPublisher<Pose2d> drivePose = driveStateTable.getStructTopic("Pose", Pose2d.struct)
                        .publish();
        private final StructPublisher<ChassisSpeeds> driveSpeeds = driveStateTable
                        .getStructTopic("Speeds", ChassisSpeeds.struct).publish();
        private final StructArrayPublisher<SwerveModuleState> driveModuleStates = driveStateTable
                        .getStructArrayTopic("ModuleStates", SwerveModuleState.struct).publish();
        private final StructArrayPublisher<SwerveModuleState> driveModuleTargets = driveStateTable
                        .getStructArrayTopic("ModuleTargets", SwerveModuleState.struct).publish();
        private final StructArrayPublisher<SwerveModulePosition> driveModulePositions = driveStateTable
                        .getStructArrayTopic("ModulePositions", SwerveModulePosition.struct).publish();
        private final DoublePublisher driveTimestamp = driveStateTable.getDoubleTopic("Timestamp").publish();
        private final DoublePublisher driveOdometryFrequency = driveStateTable.getDoubleTopic("OdometryFrequency")
                        .publish();

        /* Mechanisms to represent the swerve module states */
        private final Mechanism2d[] m_moduleMechanisms = new Mechanism2d[] {
                        new Mechanism2d(1, 1), new Mechanism2d(1, 1), new Mechanism2d(1, 1), new Mechanism2d(1, 1),
        };
        /* A direction and length changing ligament for speed representation */
        private final MechanismLigament2d[] m_moduleSpeeds = new MechanismLigament2d[4];
        /* A direction changing and length constant ligament for module direction */
        private final MechanismLigament2d[] m_moduleDirections = new MechanismLigament2d[4];

        public DriveStateNtLogger(DriveStateSignalLogger telemetry) {
                this.telem = telemetry;
                for (int i = 0; i < 4; ++i) {
                        m_moduleSpeeds[i] = m_moduleMechanisms[i]
                                        .getRoot("RootSpeed", 0.5, 0.5)
                                        .append(new MechanismLigament2d("Speed", 0.5, 0));
                        m_moduleDirections[i] = m_moduleMechanisms[i]
                                        .getRoot("RootDirection", 0.5, 0.5)
                                        .append(new MechanismLigament2d("Direction", 0.1, 0, 0,
                                                        new Color8Bit(Color.kWhite)));
                        /* Telemeterize the module states to a Mechanism2d */
                        SmartDashboard.putData("Module " + i, m_moduleMechanisms[i]);
                }
        }

        // should be updated periodically in robot.periodic(), after
        // DriveStateSignalLogger.telemeterize()
        public void update() {
                DriveState state = telem.returnDriveState();
                if (state == null) {
                        return;
                }

                for (int i = 0; i < 4; ++i) {
                        m_moduleSpeeds[i].setAngle(state.ModuleStates[i].angle);
                        m_moduleDirections[i].setAngle(state.ModuleStates[i].angle);
                        m_moduleSpeeds[i].setLength(state.ModuleStates[i].speedMetersPerSecond / (2 * MaxSpeed));
                }

                /* Telemeterize the swerve drive state */
                drivePose.set(state.Pose);
                driveSpeeds.set(state.Speeds);
                driveModuleStates.set(state.ModuleStates);
                driveModuleTargets.set(state.ModuleTargets);
                driveModulePositions.set(state.ModulePositions);
                driveTimestamp.set(state.Timestamp);
                driveOdometryFrequency.set(state.OdometryPeriod == 0 ? 0 : 1.0 / state.OdometryPeriod);
        }
}