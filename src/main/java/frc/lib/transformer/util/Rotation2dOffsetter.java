package frc.lib.transformer.util;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Angle;

import frc.lib.transformer.Transformer;

public class Rotation2dOffsetter implements Transformer<Rotation2d, Rotation2d> {
    private Rotation2d offset;

    public Rotation2dOffsetter(Rotation2d offset) {
        this.offset = offset;
    }

    public Rotation2dOffsetter(Angle offset) {
        this.offset = new Rotation2d(offset);
    }

    @Override
    public Rotation2d transformInput(Rotation2d value) {
        return value.minus(offset);
    }

    @Override
    public Rotation2d transformOutput(Rotation2d value) {
        return value.plus(offset);
    }
}
