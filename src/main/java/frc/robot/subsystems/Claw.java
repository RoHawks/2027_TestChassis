package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Claw extends SubsystemBase {
        private final CANBus canBus = new CANBus("rio");
        private final TalonFX wheelMotor = new TalonFX(21, canBus);

        public Claw() {}

        public Command spin() {
            return this.startEnd(() -> wheelMotor.set(0.5), () -> wheelMotor.set(0));
        }
}
