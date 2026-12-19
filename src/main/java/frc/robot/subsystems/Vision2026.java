package frc.robot.subsystems;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Rotation2d;

import frc.lib.core.LoggableGroup;
import frc.lib.io.LimelightCameraIoBase;
import frc.lib.io.LimelightCameraIoReal;
import frc.lib.subsystem.swerve.SwerveDrive;
import frc.lib.subsystem.vision.Vision;

public class Vision2026 extends Vision {
    public Vision2026(SwerveDrive drivetrain) {
        Supplier<Rotation2d> yaw = () -> drivetrain.getPosition().getRotation();

        LimelightCameraIoBase frontStraight = makeCamera("limelight-fronts", yaw);
        LimelightCameraIoBase frontLeft = makeCamera("limelight-frontl", yaw);
        LimelightCameraIoBase backLeft = makeCamera("limelight-backl", yaw);

        super(
                "Vision",
                drivetrain,
                Fields.FRC_2026_REBUILT_ANDY_MARK.loadField(),
                frontStraight,
                frontLeft,
                backLeft);
        addChild(
                "Cameras",
                new LoggableGroup()
                        .addChild("FrontStraight", frontStraight)
                        .addChild("FrontLeft", frontLeft)
                        .addChild("BackLeft", backLeft));
    }

    private static LimelightCameraIoBase makeCamera(
            String hostname, Supplier<Rotation2d> yawSupplier) {
        if (Logger.hasReplaySource()) {
            return new LimelightCameraIoBase();
        }
        return new LimelightCameraIoReal(hostname, yawSupplier);
    }
}
