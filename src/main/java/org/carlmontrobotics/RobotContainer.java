package org.carlmontrobotics;

//199 files 
import org.carlmontrobotics.subsystems.Drivetrain;
import org.carlmontrobotics.commands.*;
import static org.carlmontrobotics.Constants.OI.Driver.*;

import org.carlmontrobotics.Constants.OI;

import edu.wpi.first.wpilibj.GenericHID;
//commands
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;

public class RobotContainer {
  private final Drivetrain drivetrain = new Drivetrain();
  public final GenericHID driverController = new GenericHID(OI.Driver.port);
  
  public RobotContainer() {
    setBindingsDriver();
  }

  private void setBindingsDriver() {
    new JoystickButton(driverController, BRAKE_BUTTON) //button so that robot doesnt run away during testing auton
        .onTrue(Commands.runOnce(() -> {
            drivetrain.stop();
            CommandScheduler.getInstance().cancelAll();
        }, drivetrain));
    new JoystickButton(driverController, TURN_TO_0_BUTTON) //turns directly forward
        .whileTrue(new AlignToAngle(drivetrain, 0.0));

    // Snap to 180 degrees (facing the shelf)
    new JoystickButton(driverController, TURN_TO_180_BUTTON) //turns directly backwards 
        .whileTrue(new AlignToAngle(drivetrain, 180.0));
  }

  public Command getAutonomousCommand() {
    return new AutonDrive(drivetrain);
  }

}