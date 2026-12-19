package frc.lib.transformer.util;

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Second;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;

import frc.lib.transformer.Transformer;

public class WheelAdapter {
    private final Distance circumference;
    private final double reductionRatio;

    public WheelAdapter(Distance wheelRadius, double reductionRatio) {
        this.reductionRatio = reductionRatio;

        circumference = wheelRadius.times(2 * Math.PI);
    }

    public Transformer<Angle, Distance> positionTransformer() {
        return new PerRatio<>(Rotations.of(reductionRatio).div(circumference));
    }

    public Transformer<AngularVelocity, LinearVelocity> velocityTransformer() {
        return new PerRatio<>(RotationsPerSecond.of(reductionRatio).div(circumference.per(Second)));
    }

    public Transformer<AngularAcceleration, LinearAcceleration> accelerationTransformer() {
        return new PerRatio<>(
                RotationsPerSecondPerSecond.of(reductionRatio)
                        .div(circumference.per(Second).per(Second)));
    }
}
