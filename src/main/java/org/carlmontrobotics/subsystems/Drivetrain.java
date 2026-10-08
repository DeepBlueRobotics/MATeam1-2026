package org.carlmontrobotics.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.carlmontrobotics.Constants.Drivetrain.*;
import edu.wpi.first.wpilibj.drive.MecanumDrive;

//lib199
import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

//rev
import com.revrobotics.spark.SparkBase;

public class Drivetrain extends SubsystemBase{
    
    private SparkBase frontLeft;
    private SparkBase frontRight;
    private SparkBase backLeft;
    private SparkBase backRight;

    private MecanumDrive mecanumDrive;

  public Drivetrain(int FRONT_LEFT_MOTOR_ID, int FRONT_RIGHT_MOTOR_ID, int BACK_LEFT_MOTOR_ID, int BACK_RIGHT_MOTOR_ID) {
    frontLeft = MotorControllerFactory.createSpark(FRONT_LEFT_MOTOR_ID,MotorConfig.NEO);
    frontRight = MotorControllerFactory.createSpark(FRONT_RIGHT_MOTOR_ID,MotorConfig.NEO);
    backLeft = MotorControllerFactory.createSpark(BACK_LEFT_MOTOR_ID,MotorConfig.NEO);
    backRight = MotorControllerFactory.createSpark(BACK_RIGHT_MOTOR_ID,MotorConfig.NEO);
  
    mecanumDrive = new MecanumDrive(
    frontLeft::set, 
    backLeft::set,   
    frontRight::set, 
    backRight::set
);
  }
  public void driveCartesian(double forward, double strafe, double rotate) {
    mecanumDrive.driveCartesian(forward, strafe, rotate);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
  public void changeMode(){
  }
  
    
}
