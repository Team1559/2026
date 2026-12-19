package frc.lib.util;

import java.io.IOException;
import java.util.Properties;

import frc.lib.Robot;

public class GitProperties {
    private static final Properties gitProperties = new Properties();

    static {
        try {
            gitProperties.load(Robot.class.getResourceAsStream("/git.properties"));
        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    public static final String BUILD_TIME = gitProperties.getProperty("build.time");
    public static final String GIT_BRANCH = gitProperties.getProperty("git.branch");
    public static final String GIT_COMMIT_ID = gitProperties.getProperty("git.commit.id");
    public static final String GIT_COMMIT_TIME = gitProperties.getProperty("git.commit.time");
    public static final boolean GIT_DIRTY =
            Boolean.parseBoolean(gitProperties.getProperty("git.dirty"));
}
