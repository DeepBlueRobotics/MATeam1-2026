package org.carlmontrobotics.subsystems;

import static org.carlmontrobotics.Constants.RampC.*;

//lib199
import org.carlmontrobotics.lib199.MotorControllerFactory;

// rev
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Ramp extends SubsystemBase{
    private SparkBase rampMotor;
    private SparkBaseConfig rampMotorConfig;
    private SparkClosedLoopController pidController;
    private RelativeEncoder rampEncoder;

  public Ramp() {
    rampMotorConfig = MotorControllerFactory.sparkConfig(MOTOR_CONFIG);
    rampMotorConfig.closedLoop.pid(kP, kI, kD);
    rampMotorConfig.softLimit.forwardSoftLimit(16.0)
        .forwardSoftLimitEnabled(true)
        .reverseSoftLimit(-0.5)
        .reverseSoftLimitEnabled(true);

    rampMotor = MotorControllerFactory.createSpark(RAMP_MOTOR_ID, MOTOR_CONFIG, rampMotorConfig);
    pidController = rampMotor.getClosedLoopController();
    rampEncoder = rampMotor.getEncoder();

    SmartDashboard.putData(this);
  }
  
@Override
  public void periodic() {
    // This method will be called once per scheduler run
  }

  @Override
  public void initSendable(SendableBuilder builder){
    super.initSendable(builder);
    builder.addDoubleProperty("Ramp Position", rampEncoder::getPosition, null);
    builder.addDoubleProperty("Ramp Velocity", rampEncoder::getVelocity, null);
    builder.addDoubleProperty("Ramp Target Setpoint", pidController::getSetpoint, null);
  }

  public void stop(){
    rampMotor.stopMotor();
  }

  public double getVelocity() {
    return rampEncoder.getVelocity();
  }

  public double getPosition() {
    return rampEncoder.getPosition();
}

public double getTargetSetpoint() {
    return pidController.getSetpoint();
}

public boolean isAtTarget() {
    double allowedOffset = 1.0; 
    return Math.abs(getTargetSetpoint() - getPosition()) < allowedOffset;
}

  public void setTargetPosition(double targetRotations) {
    pidController.setSetpoint(targetRotations, SparkBase.ControlType.kPosition);
}
}
