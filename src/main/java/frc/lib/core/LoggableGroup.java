package frc.lib.core;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Map.Entry;

public class LoggableGroup implements LoggableComponent {
    private final Map<String, LoggableComponent> children = new LinkedHashMap<>();
    private String logPath;

    public final LoggableGroup addChild(String name, LoggableComponent child) {
        if (child == null) {
            throw new NullPointerException("Child cannot be null");
        }

        if (name.contains("/")) {
            throw new IllegalArgumentException("Child name should not contain the character /");
        }
        if (name.isEmpty()) {
            throw new IllegalArgumentException("Child name cannot be empty");
        }

        if (this.children.put(name, child) != null) {
            throw new IllegalStateException("Child already exists with name: " + name);
        }

        if (logPath != null) {
            child.setLogPath(logPath + "/" + name);
        }
        return this;
    }

    @Override
    public void periodic() {
        for (LoggableComponent child : children.values()) {
            child.periodic();
        }
    }

    @Override
    public void setLogPath(String logPath) {
        if (this.logPath != null) {
            throw new IllegalStateException("Cannot set log path more than once");
        }
        this.logPath = logPath;
        for (Entry<String, LoggableComponent> entry : children.entrySet()) {
            LoggableComponent child = entry.getValue();
            String childName = entry.getKey();
            child.setLogPath(logPath + "/" + childName);
        }
    }
}
