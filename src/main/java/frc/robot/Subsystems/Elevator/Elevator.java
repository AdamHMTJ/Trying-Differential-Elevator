// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Elevator;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Rotations;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.Pair;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Elevator extends SubsystemBase {

  private final TalonFX motor1 = new TalonFX(1);
  private final TalonFX motor2 = new TalonFX(1);
  private final PositionVoltage positionVoltage = new PositionVoltage(0);
  Pair<Angle,Angle> setpointPair;


  public Elevator() {
    TalonFXConfiguration config1 = new TalonFXConfiguration();
    config1.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config1.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    config1.Feedback.SensorToMechanismRatio = 1/50; //50 rotations = 1m
    config1.Slot0.kP = 0;
    config1.Slot0.kI = 0;
    config1.Slot0.kD = 0;
    config1.Slot0.kV = 0;
    config1.Slot0.kS = 0;



    TalonFXConfiguration config2 = new TalonFXConfiguration();
    config2.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config2.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    config2.Feedback.SensorToMechanismRatio = 1/50; //50 rotations = 1m
    config2.Slot0.kP = 0;
    config2.Slot0.kI = 0;
    config2.Slot0.kD = 0;
    config2.Slot0.kV = 0;
    config2.Slot0.kS = 0;


    motor1.getConfigurator().apply(config1);
    motor2.getConfigurator().apply(config2);
  }





public Pair<Angle,Angle> calculateSetpoint(Angle angle, Distance height){
  return Pair.of(Rotations.of((height.in(Meters) * 50)).plus(angle.times(18)), Rotations.of((height.in(Meters) * 50)).minus(angle.times(18)));
}




public void goTo(Angle setpoint, Distance height){
  setpointPair = calculateSetpoint(setpoint, height);
  motor1.setControl(positionVoltage.withPosition(setpointPair.getFirst()));
  motor2.setControl(positionVoltage.withPosition(setpointPair.getSecond()));
}

public void stop(){
  motor1.stopMotor();
  motor2.stopMotor();
}














}
