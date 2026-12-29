// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;

import org.wpilib.framework.TimedRobot;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;

import frc.robot.util.LogStorage;
import frc.robot.util.RobotLog;

public class Robot extends TimedRobot {
    private Command m_autonomousCommand;

    /* The playground simulator (2027Playground, same package) uses this. */
    final RobotContainer m_robotContainer;

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    public Robot() {
        this(null);
    }

    /** @param sim only for a simulator; null on the real robot */
    Robot(SimHooks sim) {
        // Vendor logs (CTRE .hoot, REV .revlog) only go to a USB stick; without one they fill the
        // robot's storage (on the roboRIO that broke deploys). Must stay first: REVLib ignores this after any other REV call.
        LogStorage.configure();
        RobotLog.start();

        m_robotContainer = new RobotContainer(sim);
    }

    @Override
    public void robotPeriodic() {
        double loopStart = RobotLog.loopStart();
        m_timeAndJoystickReplay.update();
        CommandScheduler.getInstance().run();
        RobotLog.loopEnd(loopStart);
    }

    @Override
    public void disabledStart() {}

    @Override
    public void disabledPeriodic() {}

    @Override
    public void disabledEnd() {}

    @Override
    public void autonomousStart() {
        m_autonomousCommand = chooseAuto();

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
        }
    }

    /** The auto to run. The playground can choose another. */
    Command chooseAuto() {
        return m_robotContainer.getAutonomousCommand();
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousEnd() {
        // Cancelled here rather than in teleopStart(): autonomousEnd fires on leaving autonomous
        // regardless of what follows, so an auto disabled mid-run cannot resume where it left off
        // when the robot is re-enabled. Matches EVE.
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(m_autonomousCommand);
        }
    }

    @Override
    public void teleopStart() {}

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopEnd() {}

    // "Utility" is the 2027 name for the Driver Station's Test mode.
    @Override
    public void utilityStart() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void utilityPeriodic() {}

    @Override
    public void utilityEnd() {}

    @Override
    public void simulationPeriodic() {}
}
