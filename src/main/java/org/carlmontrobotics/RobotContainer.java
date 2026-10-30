// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics;

// 199 files
import org.carlmontrobotics.subsystems.*;
import org.carlmontrobotics.commands.*;

import static org.carlmontrobotics.Constants.OI;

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

  //1. using GenericHID allows us to use different kinds of controllers
  //2. Use absolute paths from constants to reduce confusion

  // add this here: private final myRamp = new MyRamp();
  public final GenericHID driverController = new GenericHID(OI.Driver.port);
  public final GenericHID manipulatorController = new GenericHID(OI.Manipulator.port);
  //MyRamp ramp = new MyRamp();
  Drivetrain drivetrain = new Drivetrain();
  MyRamp ramp = new MyRamp();

  public RobotContainer() {

    setDefaultCommands();
    setBindingsDriver();
    setBindingsManipulator();
  }

  private void setDefaultCommands() {
    // drivetrain.setDefaultCommand(new TeleopDrive(
    //   drivetrain,
    //   () -> ProcessedAxisValue(driverController, Axis.kLeftY)),
    //   () -> ProcessedAxisValue(driverController, Axis.kLeftX)),
    //   () -> ProcessedAxisValue(driverController, Axis.kRightX)),
    //   () -> driverController.getRawButton(OI.Driver.slowDriveButton)
    // ));
    drivetrain.setDefaultCommand(new Drive(
      processedAxisValue(driverController, Axis.kLeftY),
      processedAxisValue(driverController, Axis.kRightX),
      processedAxisValue(driverController, Axis.kRightY),
      drivetrain));
    // DoubleSupplier leftY, DoubleSupplier rightX, DoubleSupplier rightY, Drivetrain drivetrain
    
  }
  private void setBindingsDriver() {
    new JoystickButton(driverController, Button.kY.value).onTrue(new InstantCommand(Drivetrain::changeDriverMode, drivetrain));
  }
  private void setBindingsManipulator() {
    // new JoystickButton(manipulatorController, Button.kLeftBumper.value).onTrue(new RampForward()).onFalse(new StopRamp());
    // new JoystickButton(manipulatorController, Button.kLeftBumper.value).onTrue(new RampBackward()).onFalse(new StopRamp());
    // /** 
    new JoystickButton(manipulatorController, Button.kLeftBumper.value).whileTrue(new RampForward(ramp));
    new JoystickButton(manipulatorController, Button.kRightBumper.value).whileTrue(new RampBackward(ramp));
  }
    
  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }

  /**
   * Flips an axis' Y coordinates upside down, but only if the select axis is a joystick axis
   * 
   * @param hid The controller/plane joystick the axis is on
   * @param axis The processed axis
   * @return The processed value.
   */
  private double getStickValue(GenericHID hid, Axis axis) {
    return hid.getRawAxis(axis.value) * (axis == Axis.kLeftY || axis == Axis.kRightY ? -1 : 1);
  }
  /**
   * Processes an input from the joystick into a value between -1 and 1, sinusoidally instead of linearly
   * 
   * @param value The value to be processed.
   * @return The processed value.
   */
  private double inputProcessing(double value) {
    double processedInput;
    // processedInput =
    // (((1-Math.cos(value*Math.PI))/2)*((1-Math.cos(value*Math.PI))/2))*(value/Math.abs(value));
    processedInput = Math.copySign(((1 - Math.cos(value * Math.PI)) / 2) * ((1 - Math.cos(value * Math.PI)) / 2),
        value);
    return processedInput;
  }
  /**
   * Combines both getStickValue and inputProcessing into a single function for processing joystick outputs
   * 
   * @param hid The controller/plane joystick the axis is on
   * @param axis The processed axis
   * @return The processed value.
   */
  private DoubleSupplier processedAxisValue(GenericHID hid, Axis axis){
    return () -> inputProcessing(getStickValue(hid, axis));
  }
}
