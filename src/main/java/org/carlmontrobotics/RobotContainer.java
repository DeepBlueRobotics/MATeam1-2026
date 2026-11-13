// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics;

// 199 files
import org.carlmontrobotics.subsystems.*;
import org.carlmontrobotics.commands.*;

import static org.carlmontrobotics.Constants.OI.DumperC.*;
import static org.carlmontrobotics.Constants.OI.Driver.*;

import java.util.function.DoubleSupplier;

import org.carlmontrobotics.Constants.OI;

import edu.wpi.first.wpilibj2.command.button.Trigger;

//controllers
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController.Axis;

//commands
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.PrintCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj.XboxController.Button;

//control bindings
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.POVButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;


public class RobotContainer {
  
  public final GenericHID driverController = new GenericHID(OI.Driver.port);
  Dumper dumper = new Dumper();

  public RobotContainer() {
    setBindingsDriver();
  }

  private void setBindingsDriver() {
    new JoystickButton(driverController, RAMP_BUTTON).whileTrue(new MoveDumper(dumper));
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
