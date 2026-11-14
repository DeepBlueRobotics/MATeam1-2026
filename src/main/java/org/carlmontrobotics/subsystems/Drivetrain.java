// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.revrobotics.spark.SparkBase;

import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

import org.carlmontrobotics.Constants.OI.DrivetrainC;

public class Drivetrain extends SubsystemBase {
  /** Creates a new Drivetrain. */
  SparkBase leftMotor;
  SparkBase rightMotor;
  public static boolean isArcadeDrive = false;

  public Drivetrain() {
    leftMotor = MotorControllerFactory.createSpark(4, MotorConfig.NEO);
    rightMotor = MotorControllerFactory.createSpark(4, MotorConfig.NEO);

  }

  public void tankDrive(double leftSpeed, double rightSpeed){
    leftMotor.set(leftSpeed);
    rightMotor.set(rightSpeed);
  }

  public void arcadeDrive(double speed, double turn) {
    leftMotor.set(MathUtil.clamp(speed + turn,-1,01) * DrivetrainC.MOTOR_SLOWDOWN);
    rightMotor.set(MathUtil.clamp(speed - turn,-1,01) * DrivetrainC.MOTOR_SLOWDOWN);
  }

  public static void changeDriverMode() {
    if (isArcadeDrive == false) {
      isArcadeDrive = true;
    }
    else
      isArcadeDrive = false;
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}