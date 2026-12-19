package frc.lib.subsystem.vision;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;

import java.util.LinkedHashMap;
import java.util.LinkedList;
import java.util.List;
import java.util.Map;

import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.units.measure.Distance;

import frc.lib.core.LoggableSubsystem;
import frc.lib.subsystem.vision.AprilTagSensor.PoseObservation;
import frc.lib.subsystem.vision.AprilTagSensor.PoseObservationType;

public class Vision extends LoggableSubsystem {
    private static final double LINEAR_STD_DEV_BASELINE = 0.4;
    private static final double ANGULAR_STD_DEV_BASELINE = 0.2;
    private static final double LINEAR_STD_DEV_MEGATAG_2_FACTOR = 1;
    private static final double ANGULAR_STD_DEV_MEGATAG_2_FACTOR = Double.POSITIVE_INFINITY;
    private static final double MAX_AMBIGUITY = 0.1;
    private static final Distance MAX_Z_ERROR = Inches.of(3);
    private final AprilTagSensor[] cameras;
    private final VisionConsumer visionConsumer;
    private final Map<Integer, Pose3d> tagPoses = new LinkedHashMap<>();
    private final Field field;

    public Vision(
            String name, VisionConsumer visionConsumer, Field field, AprilTagSensor... cameras) {
        super(name);
        this.visionConsumer = visionConsumer;
        this.field = field;
        List<FieldTag> aprilTagList = field.getTags();
        for (FieldTag i : aprilTagList) {
            this.tagPoses.put(i.getID(), i.getPose());
        }
        this.cameras = cameras;
    }

    @Override
    public void periodic() {
        super.periodic();
        boolean robotHasPose = false;

        List<Pose3d> seenTagPoses = new LinkedList<>();

        List<RejectedObservation> rejectedObservations = new LinkedList<>();
        List<AcceptedObservation> acceptedObservations = new LinkedList<>();

        for (AprilTagSensor cam : cameras) {
            for (int tagId : cam.getTagIds()) {
                Pose3d tagPose = tagPoses.get(tagId);
                if (tagPose != null) {
                    seenTagPoses.add(tagPose);
                }
            }

            for (PoseObservation observation : cam.getPoseObservations()) {

                if (observation.tagCount() == 0) {
                    rejectedObservations.add(
                            new RejectedObservation(observation, RejectionReason.NO_TAGS));
                    continue;
                }

                if (observation.tagCount() == 1 && observation.ambiguity() > MAX_AMBIGUITY) {
                    rejectedObservations.add(
                            new RejectedObservation(
                                    observation, RejectionReason.ONE_TAG_HIGH_AMBIGUITY));
                    continue;
                }

                if (observation.pose().getZ() > MAX_Z_ERROR.in(Meters)) {
                    rejectedObservations.add(
                            new RejectedObservation(observation, RejectionReason.HIGH_Z_ERROR));
                    continue;
                }

                if (observation.type() == PoseObservationType.MEGATAG_2
                        && RobotState.isDisabled()) {
                    rejectedObservations.add(
                            new RejectedObservation(observation, RejectionReason.MT2_AND_DISABLED));
                    continue;
                }

                if (observation.pose().getX() < 0.0
                        || observation.pose().getX() > field.getFieldLength()
                        || observation.pose().getY() < 0.0
                        || observation.pose().getY() > field.getFieldWidth()) {
                    rejectedObservations.add(
                            new RejectedObservation(observation, RejectionReason.OUT_OF_FIELD));
                    continue;
                }

                double stdDevFactor =
                        Math.pow(observation.averageTagDistance(), 2.0) / observation.tagCount();
                double linearStdDev = LINEAR_STD_DEV_BASELINE * stdDevFactor;
                double angularStdDev = ANGULAR_STD_DEV_BASELINE * stdDevFactor;

                if (observation.type() == PoseObservationType.MEGATAG_2) {
                    linearStdDev *= LINEAR_STD_DEV_MEGATAG_2_FACTOR;
                    angularStdDev *= ANGULAR_STD_DEV_MEGATAG_2_FACTOR;
                }

                acceptedObservations.add(
                        new AcceptedObservation(observation, linearStdDev, angularStdDev));

                visionConsumer.addVisionMeasurement(
                        observation.pose().toPose2d(),
                        observation.timestamp(),
                        VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));
                robotHasPose = true;
            }
        }

        List<Pose3d> robotPosesAccepted = new LinkedList<>();
        List<Pose3d> robotPosesRejected = new LinkedList<>();

        for (RejectedObservation observation : rejectedObservations) {
            robotPosesRejected.add(observation.observation.pose());
        }

        for (AcceptedObservation observation : acceptedObservations) {
            robotPosesAccepted.add(observation.observation.pose());
        }

        logger().dashboard("HasVisionRead", robotHasPose)
                .debug("TagPoses", seenTagPoses.toArray(Pose3d[]::new))
                .debug("RobotPosesAccepted", robotPosesAccepted.toArray(Pose3d[]::new))
                .debug("RobotPosesRejected", robotPosesRejected.toArray(Pose3d[]::new))
                .debug(
                        "RejectedObservations",
                        rejectedObservations.toArray(RejectedObservation[]::new))
                .debug(
                        "AcceptedObservations",
                        acceptedObservations.toArray(AcceptedObservation[]::new));
    }

    public enum RejectionReason {
        NO_TAGS,
        ONE_TAG_HIGH_AMBIGUITY,
        HIGH_Z_ERROR,
        MT2_AND_DISABLED,
        OUT_OF_FIELD,
    }

    public record RejectedObservation(PoseObservation observation, RejectionReason reason) {}

    public record AcceptedObservation(
            PoseObservation observation, double linearStdDev, double angularStdDev) {}
}
