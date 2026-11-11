package org.carlmontrobotics;

//199 files
import static org.carlmontrobotics.Constants.OI;

import org.carlmontrobotics.commands.BalanceCommand;
import org.carlmontrobotics.subsystems.Drivetrain;

//controllers
import edu.wpi.first.wpilibj.GenericHID;

//commands
import edu.wpi.first.wpilibj2.command.Command;

public class RobotContainer {
  public final Drivetrain drivetrain = new Drivetrain();
  public final GenericHID driverController = new GenericHID(OI.Driver.port);
  public final GenericHID manipulatorController = new GenericHID(OI.Manipulator.port);

  public RobotContainer() {
    getAutonomousCommand();
  }

  public Command getAutonomousCommand() {
    return new BalanceCommand(null);
  }
}
