package frc.robot.subsystems;

import edu.wpi.first.wpilibj.motorcontrol.PWMSparkMax;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class MotorSubsystem extends SubsystemBase {

  private final PWMSparkMax motor = new PWMSparkMax(2);

  public MotorSubsystem() {
    motor.setSafetyEnabled(true);
    stop();
  }

  public void forward() {
    motor.set(0.5);
  }

  public void reverse() {
    motor.set(-0.5);
  }

  public void stop() {
    motor.set(0);
  }

}
