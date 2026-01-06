// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.ctre.phoenix6.signals.NeutralModeValue;

public class Grabber extends SubsystemBase {
  /** Creates a new Grabber. */
  public enum States {
    INITIALIZING,
    INITIALIZED,
    NOT_INITIALIZED
  }
  public enum GrabberPlacement {
    L1, L2, L3, L4,
    GROUND,
    FEEDER,
    REST,
    BARGE,
    PROCESSOR
  }
  public enum IntakeOutake {
    INTAKE,
    OUTAKE,
    NOTHING,
  }

  TalonFX turnMotor = new TalonFX(0);
  TalonFX grabMotor = new TalonFX(1);
  MotionMagicVoltage motionmagic = new MotionMagicVoltage(0)
  DigitalInput limitSwitch = new DigitalInput(0);

  static double target = 0;
  static IntakeOutake currentIntakeOuttake = IntakeOutake.NOTHING;
  static GrabberPlacement currentGrabberPlacement = GrabberPlacement.REST;
  static States currentStates = States.INITIALIZING;

  static double auxFF;
  static double grabberAngle;
  public Grabber() {
    TalonFXConfiguration configs = new TalonFXConfiguration();
    TalonFXConfiguration grabConfigs = new TalonFXConfiguration();

    var slot0 = configs.Slot0;
    var motionMagicConfig = configs.MotionMagic;

    slot0.kP = 13;
    slot0.kI = 0;
    slot0.kD = 0;

    motionMagicConfig.MotionMagicAcceleration = 50;
    motionMagicConfig.MotionMagicCruiseVelocity = 50;

    configs.CurrentLimits.StatorCurrentLimit = 35;
    configs.CurrentLimits.StatorCurrentLimitEnable = true;

    turnMotor.getConfigurator().apply(configs);

    grabConfigs.CurrentLimits.StatorCurrentLimit = 60;
    grabConfigs.CurrentLimits.StatorCurrentLimitEnable = true;
    
    grabMotor.setNeutralMode(NeutralModeValue.Brake);

    grabMotor.getConfigurator().apply(grabConfigs);
  }
    
  public States getState() {
    return currentState;
  }

  public GrabberPlacement getGrabberPlacement() {
    return currentGrabberPlacement;
  }

  public intakeOuttake getIntakeOuttake() {
    return currentIntakeOutake;
  }

  public void setState(States state){
    currentState = state;
  }

  public void setGrabberPlacement (GrabberPlacement placement){
    currentGrabberPlacement = placement;
  }

  public void setIntakeOuttake(intakeOuttake intakeouttake){
    currentIntakeOuttake = intakeouttake;
  }
  public boolean getLimitSwitch(){
    return limitSwitch.get();
  }
  public double getPos() {
    return turnMotor.getPosition().getValueAsDouble();
  }
  public void setPos(double pos){
    turnMotor.setPosition(pos);
  }
  public void moveMotor(double pos) {
    target = pos;
    turnMotor.setControl(motionmagic.withPosition(target));
  }
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    grabberAngle = (getPos() * 360/ Constants.GEAR_RATIO);
    auxFF = 0.13 * Math.sin(Math.toRadians(grabberAngle));

    switch (currentState) {
      case NOT_INITIALIZED:
        break;
      case INITIALIZING:
        break;
      
      case INITIALIZED:
        switch(currentIntakeOuttake) {
          case INTAKE:
            grabMotor.set(0);
            break;
          case OUTTAKE:
            grabMotor.set(-0.6);
            break;
          case NOTHING:
            grabMotor.set(0);
            break;
        }
        break;
    }
  }
}
