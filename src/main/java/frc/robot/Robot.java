// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj.TimedRobot;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/**
 * This sample program shows how to control a motor using a joystick. In the
 * operator control part
 * of the program, the joystick is read and the value is written to the motor.
 *
 * <p>
 * Joystick analog values range from -1 to 1 and motor controller inputs also
 * range from -1 to 1
 * making it easy to work together.
 *
 * <p>
 * In addition, the encoder value of an encoder connected to ports 0 and 1 is
 * consistently sent
 * to the Dashboard.
 */
public class Robot extends TimedRobot {

  private static final int kMotorCANId1 = 11;
  private static final int kMotorCANId2 = 12;
  private static final double kP_Velocity = .001;
  private static final double kI_Velocity = .0;
  private static final double kD_Velocity = .0005;
  private static final double kFF_V = 1.08 / 6750.0;
  private static final double kMinOutput = -1.0;
  private static final double kMaxOutput = 1.0;
  private static final double kVoltageRef = 12.0;
  private static final double kMinShooterSpeed = 100.0;

  private static final double weight = 0.90;

  private static double lastSetPoint = 0.0;
  private static double last_kP = kP_Velocity;
  private static double last_kD = kD_Velocity;
  private static double displayedRPMs = 0;

  private SparkFlex m_motor1;
  private SparkFlex m_motor2;
  private SparkFlexConfig m_config1;
  private SparkFlexConfig m_config2;

  private SparkClosedLoopController m_closedLoopController;

  /** Called once at the beginning of the robot program. */
  public Robot() {
    m_motor1 = new SparkFlex(kMotorCANId1, MotorType.kBrushless);
    m_config1 = new SparkFlexConfig();

    m_motor2 = new SparkFlex(kMotorCANId2, MotorType.kBrushless);
    m_config2 = new SparkFlexConfig();

    m_closedLoopController = m_motor1.getClosedLoopController();

    // Set PID gains for velocity control (e.g., in slot 0, the default)
    m_config1.voltageCompensation(kVoltageRef).closedLoop
        .p(kP_Velocity)
        .i(kI_Velocity)
        .d(kD_Velocity)
        .outputRange(kMinOutput, kMaxOutput) // e.g., -1 to 1 for full range
            .feedForward
        // kV is now in Volts, so we multiply by the nominal voltage (12V)
        .kV(kFF_V);

    m_config2.voltageCompensation(kVoltageRef).follow(m_motor1, true);

    // Apply the configuration to the motor controller
    m_motor1.configure(m_config1, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    m_motor2.configure(m_config2, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

  }

  /*
   * The RobotPeriodic function is called every control packet no matter the
   * robot mode.
   */
  @Override
  public void robotPeriodic() {
    try {
      double rpms = m_motor1.getEncoder().getVelocity();
      displayedRPMs = (weight*displayedRPMs) + ((1-weight)*rpms);
      SmartDashboard.putString("DB/String 5", String.format("Rpms: %.1f", displayedRPMs));
      SmartDashboard.putString("DB/String 6", String.format("kP: %.1f", last_kP));
      SmartDashboard.putString("DB/String 7", String.format("kF: %.1f", last_kD));
    } catch (Exception e) {
      SmartDashboard.putString("DB/String 5", "Error");
      System.err.println("RPM Error: " + e.toString());
    }
  }

  /** The teleop periodic function is called every control packet in teleop. */
  @Override
  public void teleopPeriodic() {
    double rpms = lastSetPoint;
    double kP = last_kP;
    double kD = last_kD;

    try {
      String s_rpms = SmartDashboard.getString("DB/String 0", "0");
      String s_kP = SmartDashboard.getString("DB/String 1", Double.toString(kP_Velocity));
      String s_kD = SmartDashboard.getString("DB/String 1", Double.toString(kD_Velocity));

      rpms = Double.parseDouble(s_rpms);
      kP = Double.parseDouble(s_kP);
      kD = Double.parseDouble(s_kD);

    } catch (NumberFormatException e) {
      System.err.println("Setting RPMs: " + e.toString());
      rpms = lastSetPoint;
    }

    if (SmartDashboard.getBoolean("DB/Button 1", false)) {
      boolean change = false;
      if (rpms != lastSetPoint) {
        System.out.println("Setting RPMs to " + rpms);
      }

      if (kP != last_kP) {
        System.out.println("Setting kP to " + kP);
        m_config1.closedLoop.p(kP);
        change=true;
      }

      if (kD != last_kD) {
        System.out.println("Setting kD to " + kD);
        m_config1.closedLoop.d(kD);
        change=true;
      }

      if (change) {
        m_motor1.configure(m_config1, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        last_kD=kD;
        last_kP=kP;
      }  

      this.setShooterSpeed(rpms);
    } else {
      this.setShooterSpeed(0);    }
    lastSetPoint = rpms;

  }

  public void setShooterSpeed(double speed) {
    if (speed > kMinShooterSpeed) {
      m_closedLoopController.setSetpoint(speed, ControlType.kVelocity);
    } else {
      m_motor1.set(0.0);
    }
  }
}
