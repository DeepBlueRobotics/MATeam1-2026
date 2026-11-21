package org.carlmontrobotics;

import org.carlmontrobotics.subsystems.*;
import org.carlmontrobotics.commands.*;
import org.carlmontrobotics.Constants.OI;

import static org.carlmontrobotics.Constants.OI.Driver.*;
import static org.carlmontrobotics.Constants.OI.DumperC.*;

import java.util.function.BooleanSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController.Axis;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.POVButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class RobotContainer {
  private final Drivetrain drivetrain = new Drivetrain();
  public final Dumper dumper = new Dumper();
  public final GenericHID driverController = new GenericHID(OI.Driver.port);
  private SendableChooser<Command> autoChooser = new SendableChooser<>();

  public RobotContainer() {
    setDefaultCommands();
    setBindingsDriver();
    registerCustomAutos();
    SmartDashboard.putData("Auto Chooser", autoChooser);
  }

  private void setDefaultCommands() {
    drivetrain.setDefaultCommand(new TeleopDrive(
      drivetrain,
      () -> processedAxisValue(driverController, Axis.kLeftY),
      () -> processedAxisValue(driverController, Axis.kLeftX),
      () -> processedAxisValue(driverController, Axis.kRightX),
      () -> driverController.getRawButton(SLOW_MODE_BUTTON)
    ));
  }

  private void setBindingsDriver() {
    new JoystickButton(driverController, ZERO_HEADING_BUTTON)
        .onTrue(new InstantCommand(drivetrain::zeroGyroHeading, drivetrain));
    new JoystickButton(driverController, FIELD_ORIENTATION_BUTTON)
        .onTrue(new InstantCommand(drivetrain::changeFieldOriented, drivetrain));
    new JoystickButton(driverController, BALANCE_BUTTON)
        .toggleOnTrue(new BalanceCommand(drivetrain, 1));
    axisTrigger(driverController, RAMP_TRIGGER, TRIGGER_TOLERANCE)
        .whileTrue(new MoveUp(dumper))
        .whileFalse(new MoveDown(dumper));

    new POVButton(driverController, 0)
        .onTrue(new AlignToAngle(drivetrain, 0.0));
    new POVButton(driverController, 90)
        .onTrue(new AlignToAngle(drivetrain, 90.0));
    new POVButton(driverController, 180)
        .onTrue(new AlignToAngle(drivetrain, 180.0));
    new POVButton(driverController, 270)
        .onTrue(new AlignToAngle(drivetrain, -90.0));
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  private void registerCustomAutos() {
    autoChooser.addOption("Drive forward 1sec", new AutonDrive(drivetrain, 1, 1.0));
    autoChooser.addOption("Drive forward 1.5sec", new AutonDrive(drivetrain, 1, 1.5));
    autoChooser.addOption("Drive forward 2sec", new AutonDrive(drivetrain, 1, 2.0));
    autoChooser.addOption("Drive backward 1sec", new AutonDrive(drivetrain, -1, 1.0));
    autoChooser.addOption("Drive backward 1.5sec", new AutonDrive(drivetrain, -1, 1.5));
    autoChooser.addOption("Drive backward 2sec", new AutonDrive(drivetrain, -1, 2.0));
    autoChooser.addOption("Drive until edge of balance beam until 3 sec",
      new AutonDriveUntilTilt(drivetrain, -1, 3.0)
    );
    autoChooser.addOption("Score",
      new SequentialCommandGroup(
        new MoveUp(dumper).withTimeout(4),
        new AutonDrive(drivetrain, -1, 0.3),
        new MoveDown(dumper)
      )
    );
    autoChooser.addOption("Score and drive backwards until edge of balance beam",
      new SequentialCommandGroup(
        new MoveUp(dumper).withTimeout(4),
        new AutonDrive(drivetrain, -1, 0.3),
        new MoveDown(dumper),
        new AutonDriveUntilTilt(drivetrain, -1, 3.0)
      )
    );
    autoChooser.addOption("Score and drive backwards until edge of balance beam, then balance",
      new SequentialCommandGroup(
        new MoveUp(dumper).withTimeout(4),
        new AutonDrive(drivetrain, -1, 0.3),
        new MoveDown(dumper),
        new AutonDriveUntilTilt(drivetrain, -1, 3.0),
        new BalanceCommand(drivetrain, -1)
      )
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
