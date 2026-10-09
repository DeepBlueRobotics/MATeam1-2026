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
    private SparkBase backLeft;
    private SparkBase frontRight;
    private SparkBase backRight;

    private MecanumDrive mecanumDrive;

  public Drivetrain(int FRONT_LEFT_MOTOR_ID, int BACK_LEFT_MOTOR_ID, int FRONT_RIGHT_MOTOR_ID, int BACK_RIGHT_MOTOR_ID) {
    frontLeft = MotorControllerFactory.createSpark(FRONT_LEFT_MOTOR_ID,MotorConfig.NEO);
    backLeft = MotorControllerFactory.createSpark(BACK_LEFT_MOTOR_ID,MotorConfig.NEO);
    frontRight = MotorControllerFactory.createSpark(FRONT_RIGHT_MOTOR_ID,MotorConfig.NEO);
    backRight = MotorControllerFactory.createSpark(BACK_RIGHT_MOTOR_ID,MotorConfig.NEO);

    // Right side motors usually need to be inverted for Mecanum
    /*
    frontRight.setInverted(true);
    backRight.setInverted(true);
    */
  
    mecanumDrive = new MecanumDrive(
    frontLeft::set, 
    backLeft::set,   
    frontRight::set, 
    backRight::set
);
  }
  public void driveCartesian(double xSpeed, double ySpeed, double zRotation) {
    mecanumDrive.driveCartesian(xSpeed, ySpeed, zRotation);
  }  

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
  public void changeMode(){
  }
  
    
}
