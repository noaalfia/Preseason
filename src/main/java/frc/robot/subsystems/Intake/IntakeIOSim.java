package frc.robot.subsystems.Intake;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.lib.utils.MotorUtils.UnitsConversion;
import frc.lib.utils.motorSim.MotorSim;
import frc.robot.Constants.IOConstants;
import frc.robot.Constants.IntakeConstants;

public class IntakeIOSim implements IntakeIO {
    private final MotorSim spinMotor;

    public IntakeIOSim() {
        spinMotor = new MotorSim(
            DCMotor.getFalcon500Foc(IntakeConstants.Sim.SPIN_NUM_OF_MOTORS),
            IntakeConstants.Sim.SPIN_GEARING,
            IntakeConstants.Sim.SPIN_JKG,
            IntakeConstants.Sim.SPIN_STD_DEV_POSITION,
            IntakeConstants.Sim.SPIN_STD_DEV
        );
    }

    @Override
    public void spinRunVolts(double volts) {
        spinMotor.setVoltageOutput(volts);
    }

    @Override
    public void setSpinPercentageOutput(double power) {
        spinMotor.setPercentageOutput(power);
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        spinMotor.updateMotorOutputs(IOConstants.TIME_UPDATE);

        inputs.isSpinMotorConnected = true;

        inputs.spinPower = UnitsConversion.voltsToPower(spinMotor.getAppliedVoltage());
        inputs.spinCurrentAmps = spinMotor.getAppliedVoltage();
        inputs.spinVoltage = spinMotor.getAppliedVoltage();
        inputs.spinVelocityRPS = spinMotor.getVelocity();
    }

}
