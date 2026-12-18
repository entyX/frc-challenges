package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.PWMSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import org.junit.jupiter.api.Test;

class MotorButtonTest {

  @Test
  void motorRunsWhileAHeldAndStopsWhenReleased() {
    HAL.initialize(500, 0);

    Robot robot = new Robot();
    XboxControllerSim controller = new XboxControllerSim(0);
    PWMSim motor = new PWMSim(2);

    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    step(robot, "robot enabled, A not pressed");
    assertEquals(0.0, motor.getSpeed(), 0.01);

    controller.setAButton(true);
    controller.notifyNewData();
    step(robot, "A pressed");
    step(robot, "A held");
    assertEquals(0.5, motor.getSpeed(), 0.01);

    controller.setAButton(false);
    controller.notifyNewData();
    step(robot, "A released");
    assertEquals(0.0, motor.getSpeed(), 0.01);

    robot.close();
  }

  private void step(Robot robot, String label) {
    robot.robotPeriodic();
    System.out.printf("%-30s motor output = %.2f%n", label, new PWMSim(2).getSpeed());
  }

}
