package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Claw extends SubsystemBase {
    private final CANBus canBus = new CANBus("rio");
    private final TalonFX wheelMotor = new TalonFX(21, canBus);
    private final int configAttempts = 3;
    private double heldPosition = 0;

    public Claw() {
        TalonFXConfiguration config = new TalonFXConfiguration();

        for (int i = 0; i < configAttempts; ++i) {
            var status = wheelMotor.getConfigurator().apply(
                    config.clone().withMotorOutput(config.MotorOutput.clone().withNeutralMode(NeutralModeValue.Brake)));
            if (status.isOK())
                break;
        }

        setDefaultCommand(hold());
    }

    public Command hold() {
        return this.runOnce(() -> {
            heldPosition = wheelMotor.getPosition().getValueAsDouble();
        }).andThen(this.run(() -> {
            double position = wheelMotor.getPosition().getValueAsDouble();
            if (position < heldPosition) {
                wheelMotor.set(0.1);
            } else {
                wheelMotor.set(0);
            }
        }));
    }

    public Command intake() {
        return this.startEnd(() -> wheelMotor.set(0.15), () -> wheelMotor.set(0));
    }

    
    public Command outtake() {
        return this.startEnd(() -> wheelMotor.set(-0.3), () -> wheelMotor.set(0));
    }
}
