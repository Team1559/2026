package frc.lib.util;

import static org.wpilib.units.Units.Rotations;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Angle;

import frc.lib.transformer.Input;

// Rest in peace chinese ba​by 2/21/2026
public class ChineseRemainderAngle {

    private final Input<Rotation2d> childOne;
    private final Input<Rotation2d> childTwo;

    private final int gearOneTeeth;
    private final int gearTwoTeeth;
    private final int largeGearTeeth;

    private final Angle minAngle;
    private final Angle maxAngle;

    /** gearOne causes consistent, small errors gearTwo causes inconsistent, large errors */
    public ChineseRemainderAngle(
            int gearOneTeeth,
            int gearTwoTeeth,
            int largeGearTeeth,
            Input<Rotation2d> childOne,
            Input<Rotation2d> childTwo,
            Angle minAngle,
            Angle maxAngle) {

        this.childOne = childOne;
        this.childTwo = childTwo;

        this.gearOneTeeth = gearOneTeeth;
        this.gearTwoTeeth = gearTwoTeeth;
        this.largeGearTeeth = largeGearTeeth;

        this.minAngle = minAngle;
        this.maxAngle = maxAngle;
    }

    public Angle getAngle() {
        Rotation2d gearOneAngle = childOne.get();
        Rotation2d gearTwoAngle = childTwo.get();

        double minErrRotations = Double.MAX_VALUE;
        Angle ans = null;
        Angle largeGearAngle =
                gearOneAngle.times((double) gearOneTeeth / largeGearTeeth).getMeasure();
        while (largeGearAngle.gte(minAngle)) {
            Rotation2d expectedGearTwoAngle =
                    Rotation2d.fromRotations(
                            largeGearAngle
                                            .times((double) largeGearTeeth / gearTwoTeeth)
                                            .in(Rotations)
                                    % 1);
            double err = Math.abs(expectedGearTwoAngle.minus(gearTwoAngle).getRotations());
            if (minErrRotations > err) {
                ans = largeGearAngle;
                minErrRotations = err;
            }
            largeGearAngle =
                    largeGearAngle.minus(Rotations.of((double) gearOneTeeth / largeGearTeeth));
        }

        largeGearAngle = gearOneAngle.times((double) gearOneTeeth / largeGearTeeth).getMeasure();

        while (largeGearAngle.lte(maxAngle)) {
            Rotation2d expectedGearTwoAngle =
                    Rotation2d.fromRotations(
                            largeGearAngle
                                            .times((double) largeGearTeeth / gearTwoTeeth)
                                            .in(Rotations)
                                    % 1);
            double err = Math.abs(expectedGearTwoAngle.minus(gearTwoAngle).getRotations());
            if (minErrRotations > err) {
                ans = largeGearAngle;
                minErrRotations = err;
            }
            largeGearAngle =
                    largeGearAngle.plus(Rotations.of((double) gearOneTeeth / largeGearTeeth));
        }
        return ans;
    }
}
