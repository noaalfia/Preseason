package frc.robot.subsystems.Intake;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {

    @AutoLog
    public class IntakeIOInputs {
        public double spinVelocityRPS = 0;
        public double spinCurrentAmps = 0;
        public double spinSetpoint = 0;
        public double spinVoltage = 0;
        public double spinPower = 0;

        public boolean isSpinMotorConnected = false;
    }

    public void setSpinPercentageOutput(double power);

    public void spinRunVolts(double volts);

    public void updateInputs(IntakeIOInputs inputs);

}
