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
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class RobotContainer {
  
  public final GenericHID driverController = new GenericHID(OI.Driver.port);
  Dumper dumper = new Dumper();

  public RobotContainer() {
    setBindingsDriver();
  }

  private void setBindingsDriver() {
    new Trigger(() -> driverController.getRawAxis(RAMP_BUTTON) > 0.5)
    .whileTrue(new MoveDumper(dumper));
}

  public Command getAutonomousCommand() {
    return Commands.sequence(
      new MoveDumper(dumper).withTimeout(4) //4sec
    );
  }
}
