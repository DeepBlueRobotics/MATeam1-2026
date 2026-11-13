// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import org.carlmontrobotics.subsystems.Dumper;
import static org.carlmontrobotics.Constants.OI.DumperC.*;
import org.carlmontrobotics.lib199.MotorControllerFactory;

public class Dumper extends SubsystemBase {
  SparkBase dumperMotor;
  SparkBaseConfig sparkBaseConfig;

  public Dumper() {
    //TODO: add limits in sparkbaseconfig
    dumperMotor = MotorControllerFactory.createSpark(DUMPER_MOTOR, DUMPER_MOTOR_TYPE, sparkBaseConfig);
    sparkBaseConfig = MotorControllerFactory.sparkConfig(DUMPER_MOTOR_TYPE);
    sparkBaseConfig
      .idleMode(IdleMode.kBrake);
  }
  public void move(double speed){
    dumperMotor.set(speed);
  }
  @Override
  public void periodic() {
  }
}
