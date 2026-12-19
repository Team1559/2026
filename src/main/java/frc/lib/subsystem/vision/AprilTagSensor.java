package frc.lib.subsystem.vision;

import org.wpilib.math.geometry.Pose3d;

public interface AprilTagSensor {
    int[] getTagIds();

    PoseObservation[] getPoseObservations();

    boolean isConnected();

    public record PoseObservation(
            double timestamp,
            Pose3d pose,
            double ambiguity,
            int tagCount,
            double averageTagDistance,
            PoseObservationType type) {}

    public enum PoseObservationType {
        MEGATAG_1,
        MEGATAG_2
    }
}
