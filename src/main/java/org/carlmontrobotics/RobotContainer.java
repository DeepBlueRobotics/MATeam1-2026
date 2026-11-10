package org.carlmontrobotics;

//199 files 
import org.carlmontrobotics.subsystems.*;
import org.carlmontrobotics.subsystems.Drivetrain;
import org.carlmontrobotics.commands.*;
import org.carlmontrobotics.Constants.OI;
import static org.carlmontrobotics.Constants.OI.Driver.*;
import static org.carlmontrobotics.Constants.OI.Manipulator.*;

//controllers
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController.Axis;
import edu.wpi.first.wpilibj.XboxController.Button;

//math
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.MathUtil;

//commands
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.PrintCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;

//control bindings
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.POVButton;
import edu.wpi.first.wpilibj2.command.button.Trigger; 

public class RobotContainer {
  private final Drivetrain drivetrain = new Drivetrain();
  // public final Outtake outtake = new Outtake();
  public final GenericHID driverController = new GenericHID(OI.Driver.port);
  public final GenericHID manipulatorController = new GenericHID(OI.Manipulator.port);

  public RobotContainer() {
    setDefaultCommands();
    setBindingsDriver();
    setBindingsManipulator();
  }

  private void setDefaultCommands() {
    drivetrain.setDefaultCommand(new TeleopDrive(
      drivetrain,
      () -> processedAxisValue(driverController, Axis.kLeftY),   // forward
      () -> processedAxisValue(driverController, Axis.kLeftX),   // strafe
      () -> processedAxisValue(driverController, Axis.kRightX),   // rotate
      () -> driverController.getRawButton(SLOW_MODE_BUTTON) // slow mode
    ));
  }

  private void setBindingsDriver() {
    new JoystickButton(driverController, ZERO_GYRO_BUTTON)
        .onTrue(new InstantCommand(drivetrain::zeroGyroHeading, drivetrain));
    new JoystickButton(driverController, BRAKE_BUTTON) //button so that robot doesnt run away during testing auton
        .onTrue(Commands.runOnce(() -> {
            drivetrain.stop();
            CommandScheduler.getInstance().cancelAll();
        }, drivetrain));
  }

  private void setBindingsManipulator() {}

  public Command getAutonomousCommand() {
    //to be implemented
    return Commands.print("No autonomous command configured");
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
  
  private double processedAxisValue(GenericHID hid, Axis axis){
    return inputProcessing(getStickValue(hid, axis));
  }
}
