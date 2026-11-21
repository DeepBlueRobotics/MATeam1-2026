package org.carlmontrobotics;

// 199 files
import org.carlmontrobotics.subsystems.*;
import org.carlmontrobotics.commands.*;
import org.carlmontrobotics.Constants.OI;

// constants
import static org.carlmontrobotics.Constants.OI.Driver.*;
import static org.carlmontrobotics.Constants.OI.DumperC.*;

import java.util.function.BooleanSupplier;

// math
import edu.wpi.first.math.MathUtil;
// controllers
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController.Axis;
// commands
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
// control bindings
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class RobotContainer {
  private final Drivetrain drivetrain = new Drivetrain();
  public final Dumper dumper = new Dumper();
  public final GenericHID driverController = new GenericHID(OI.Driver.port);

  public RobotContainer() {
    setDefaultCommands();
    setBindingsDriver();
  }

  private void setDefaultCommands() {
    drivetrain.setDefaultCommand(new TeleopDrive(
      drivetrain,
      () -> processedAxisValue(driverController, Axis.kLeftY),   // forward
      () -> processedAxisValue(driverController, Axis.kLeftX),   // strafe
      () -> processedAxisValue(driverController, Axis.kRightX),  // rotate
      () -> driverController.getRawButton(SLOW_MODE_BUTTON)      // slow mode
    ));
  }

  private void setBindingsDriver() {
    new JoystickButton(driverController, ZERO_HEADING_BUTTON)
        .onTrue(new InstantCommand(drivetrain::zeroGyroHeading, drivetrain));
    new JoystickButton(driverController, FIELD_ORIENTATION_BUTTON)
        .onTrue(new InstantCommand(drivetrain::changeFieldOriented, drivetrain));
    axisTrigger(driverController, RAMP_TRIGGER, TRIGGER_TOLERANCE)
        .whileTrue(new MoveUp(dumper))
        .whileFalse(new MoveDown(dumper));
  }

  public Command getAutonomousCommand() {
    return Commands.sequence(
      // new MoveDumper(dumper, () -> true).withTimeout(4), // 4sec
      // new MoveDumper(dumper, () -> false).withTimeout(2) // Lower 2sec
    );
  }

  private double getStickValue(GenericHID hid, Axis axis) {
    return hid.getRawAxis(axis.value) * (axis == Axis.kLeftY || axis == Axis.kRightY ? -1 : 1);
  }

  private double inputProcessing(double value) {
    double processedInput;
    double input = MathUtil.applyDeadband(value, DEAD_BAND_VALUE);
    processedInput = Math.copySign(
      ((1 - Math.cos(input * Math.PI)) / 2) * ((1 - Math.cos(input * Math.PI)) / 2), input);
    return processedInput;
  }

  private double processedAxisValue(GenericHID hid, Axis axis) {
    return inputProcessing(getStickValue(hid, axis));
  }

  private Trigger axisTrigger(GenericHID controller, Axis axis, double threshold) {
    return new Trigger((BooleanSupplier) (() -> Math.abs(getStickValue(controller, axis)) > threshold));
  }
}
