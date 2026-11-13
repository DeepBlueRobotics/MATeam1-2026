package org.carlmontrobotics;

//199 files
import static org.carlmontrobotics.Constants.OI;
import static org.carlmontrobotics.Constants.OI.Driver.*;
import static org.carlmontrobotics.Constants.DrivetrainC.balancekD;

import org.carlmontrobotics.commands.BalanceCommand;
import org.carlmontrobotics.subsystems.Drivetrain;

//controllers
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;

//commands
import edu.wpi.first.wpilibj2.command.Command;

public class RobotContainer {
  public final Drivetrain drivetrain = new Drivetrain();
  public final GenericHID driverController = new GenericHID(OI.Driver.port);
  public final GenericHID manipulatorController = new GenericHID(OI.Manipulator.port);

  public RobotContainer() {
    setBindingsDriver();
  }

  private void setBindingsDriver() {
    new JoystickButton(driverController, BALANCE_BUTTON)
        .whileTrue(new BalanceCommand(drivetrain));
  }  

  public Command getAutonomousCommand() {
    return new BalanceCommand(drivetrain);
  }
}
