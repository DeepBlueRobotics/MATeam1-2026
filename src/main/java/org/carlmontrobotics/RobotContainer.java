package org.carlmontrobotics;

// 199 files
import org.carlmontrobotics.subsystems.*;
import org.carlmontrobotics.commands.*;

//constants
import static org.carlmontrobotics.Constants.OI.DumperC.*;
import org.carlmontrobotics.Constants.OI;

//controllers
import edu.wpi.first.wpilibj.GenericHID;

//commands
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class RobotContainer {
  
  public final GenericHID driverController = new GenericHID(OI.Driver.port);
  Dumper dumper = new Dumper();

  public RobotContainer() {
    setBindingsDriver();
  }

  private void setBindingsDriver() {
    dumper.setDefaultCommand(
      new MoveDumper(dumper, () -> driverController.getRawAxis(RAMP_TRIGGER) > TRIGGER_TOLERANCE)
    );
}

  public Command getAutonomousCommand() {
    return Commands.sequence(
      new MoveDumper(dumper, () -> true).withTimeout(4), // 4sec
      new MoveDumper(dumper, () -> false).withTimeout(2) // Lower 2sec
    );
  }
}
