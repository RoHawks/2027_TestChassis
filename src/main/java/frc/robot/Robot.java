// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;
import edu.wpi.first.networktables.*;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.Claw;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Lights;
import frc.robot.verification.ComponentVerifier;
import frc.robot.verification.ComponentVerifier.VerificationResult.Status;

import java.io.FileReader;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;

public class Robot extends TimedRobot {
    private Command m_autonomousCommand;

    private final RobotContainer robotContainer = new RobotContainer();;
    private final HashMap<String, String> busNames = new HashMap<>();

    private final Lights lights = new Lights(1, 18);
    private final Elevator elevator = new Elevator();
    private final Claw claw = new Claw();

    private final List<ComponentVerifier.VerificationResult> results = new ArrayList<>();

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    public Robot() {
        robotContainer.joystick.povDown().onTrue(elevator.goToSetpoint(() -> Elevator.Setpoint.Down));
        robotContainer.joystick.povLeft().onTrue(elevator.goToSetpoint(() -> Elevator.Setpoint.Middle));
        robotContainer.joystick.povUp().onTrue(elevator.goToSetpoint(() -> Elevator.Setpoint.Top));
        robotContainer.joystick.y().whileTrue(claw.intake());
        robotContainer.joystick.x().whileTrue(claw.outtake());


        //Pull the CAN ID to name pairings from the can.bus file and store them
        try (FileReader reader = new FileReader(Filesystem.getDeployDirectory() + "/can.bus")) {
            StringBuilder builder = new StringBuilder();
            int i;

            while ((i = reader.read()) != -1) builder.append((char) i);
            for (String line : builder.toString().split("\n")) {
                String[] values = line.split("/");

                busNames.put(values[0], values[1].trim());
            }
        } catch (Exception ignored) {}
    }

    @Override
    public void robotInit() {
        results.addAll(ComponentVerifier.verify(robotContainer.drivetrain));
        results.add(ComponentVerifier.verifyComponent("Battery", "Battery", () -> {
            double voltage = RobotController.getBatteryVoltage();
            if (voltage < 12.2) throw new RuntimeException("Voltage is " + voltage + " V, which is below expected.", new Throwable("FAILURE"));
        }));

        verify();
    }

    @Override
    public void robotPeriodic() {
        m_timeAndJoystickReplay.update();
        CommandScheduler.getInstance().run();
    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {
        lights.periodic();
    }

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        m_autonomousCommand = robotContainer.getAutonomousCommand();

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousExit() {}

    @Override
    public void teleopInit() {
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(m_autonomousCommand);
        }

         CommandScheduler.getInstance().schedule(elevator.calibrateZero());
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopExit() {}

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void testExit() {}

    @Override
    public void simulationPeriodic() {}

    private final NetworkTable verification = NetworkTableInstance.getDefault().getTable("Component Verification");
    private void verify() {
        Thread thread = new Thread(() -> {
            lights.blink(Color.kBlue);

            try {
                Thread.sleep(15000);
            } catch (InterruptedException ignored) {}
            if (results.isEmpty()) return;

            results.sort(Comparator.comparingInt((v) -> v.status().ordinal()));
            for (ComponentVerifier.VerificationResult result : results) {
                //Either get the name from the HashMap or just use the provided name
                if (result.status() != Status.SUCCESS)
                    verification.getEntry(result.subsystem() + "/" + busNames.getOrDefault(result.name(), result.name())).setString(result.message());
            }

            Status status = results.get(results.size() - 1).status();

            SmartDashboard.putString("Component Verification", status.message);
            lights.display(status.color);
        });

        thread.start();
    }
}
