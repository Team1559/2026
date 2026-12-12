package frc.lib.core;

import java.util.Map;
import java.util.Map.Entry;

import org.wpilib.command2.SubsystemBase;

public abstract class LoggableSubsystem extends SubsystemBase {
    private final LoggableGroup children = new LoggableGroup();
    private final String name;
    private final CustomLogger logger;

    protected LoggableSubsystem(String name) {
        super(name);
        this.name = name;
        children.setLogPath(name);
        logger = new CustomLogger(name);
    }

    protected final void addChildren(Map<String, ? extends LoggableComponent> children) {
        for (Entry<String, ? extends LoggableComponent> entry : children.entrySet()) {
            this.children.addChild(entry.getKey(), entry.getValue());
        }
    }

    protected final void addChild(String name, LoggableComponent child) {
        this.addChildren(Map.of(name, child));
    }

    protected final CustomLogger logger() {
        return logger;
    }


    @Override
    public String getName() {
        return name;
    }

    @Override
    public void periodic() {
        children.periodic();
    }
}
