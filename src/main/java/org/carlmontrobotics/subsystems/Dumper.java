package org.carlmontrobotics.subsystems;

import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.RelativeEncoder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import org.carlmontrobotics.subsystems.Dumper;
import static org.carlmontrobotics.Constants.OI.DumperC.*;
import org.carlmontrobotics.lib199.MotorControllerFactory;

public class Dumper extends SubsystemBase {
  private final SparkBase dumperMotor;
  private final SparkBaseConfig config;
  private final RelativeEncoder encoder;

  public Dumper() {
    config = MotorControllerFactory.sparkConfig(DUMPER_MOTOR_TYPE);
    config
      .idleMode(IdleMode.kBrake)
      .smartCurrentLimit(20)
      .encoder.positionConversionFactor(360.0 / DUMPER_GEAR_RATIO);
    config.softLimit
      .forwardSoftLimit(MAX_ANGLE_DEG)
      .forwardSoftLimitEnabled(true)
      .reverseSoftLimit(MIN_ANGLE_DEG)
      .reverseSoftLimitEnabled(true);
    dumperMotor = MotorControllerFactory.createSpark(DUMPER_MOTOR_ID, DUMPER_MOTOR_TYPE, config);
    encoder = dumperMotor.getEncoder();
    encoder.setPosition(MIN_ANGLE_DEG);
    SmartDashboard.putData(this);
  }
  
  public void move(double speed){
    dumperMotor.set(speed);
  }

  public double getAngle() {
    return encoder.getPosition(); //deg
  }

  public void stop() {
    dumperMotor.stopMotor();
  }
  @Override
  public void periodic() {
  }

  //#region sendables
  @Override
  public void initSendable(SendableBuilder builder){
    super.initSendable(builder);
    builder.addDoubleProperty("Encoder Position", () -> encoder.getPosition(), (double v) -> encoder.setPosition(v));
    builder.addBooleanProperty("Reset Encoder", null, (boolean v) -> encoder.setPosition(MIN_ANGLE_DEG));
  }
  //#endregion

}

