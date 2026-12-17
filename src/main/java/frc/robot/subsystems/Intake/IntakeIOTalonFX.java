package frc.robot.subsystems.Intake;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants.IntakeConstants;
import frc.lib.utils.MotorUtils.UnitsConversion;

public class IntakeIOTalonFX implements IntakeIO {
    private final TalonFX spinMotorLeft;
    private final TalonFX spinMotorRight;


    private final StatusSignal<AngularVelocity> spinVelocityRPS;
    private final StatusSignal<Current> spinCurrentAmps;
    private final StatusSignal<Voltage> spinVoltage;

    private final DutyCycleOut spinPowerRequest;
    private final VoltageOut spinVoltsRequest;

    public IntakeIOTalonFX() {
        spinMotorLeft = new TalonFX(IntakeConstants.SPIN_MASTER_MOTOR_ID);
        spinMotorRight = new TalonFX(IntakeConstants.SPIN_SLAVE_MOTOR_ID);


        MotorOutputConfigs motorOutputConfig = new MotorOutputConfigs();
        motorOutputConfig.PeakForwardDutyCycle = IntakeConstants.MAX_POWER;
        motorOutputConfig.PeakReverseDutyCycle = IntakeConstants.MIN_POWER;

        CurrentLimitsConfigs currentLimitsConfig = new CurrentLimitsConfigs();
        currentLimitsConfig.StatorCurrentLimit = IntakeConstants.STATOR_CURRENT_LIMIT_SPIN;
        currentLimitsConfig.SupplyCurrentLimit = IntakeConstants.SUPPLY_CURRENT_LIMIT_SPIN;
        currentLimitsConfig.SupplyCurrentLowerLimit = IntakeConstants.SUPPLY_CURRENT_LOWER_LIMIT_SPIN;

        TalonFXConfiguration config = new TalonFXConfiguration()
            .withMotorOutput(motorOutputConfig)
            .withCurrentLimits(currentLimitsConfig);

        spinPowerRequest = new DutyCycleOut(0);
        spinVoltsRequest = new VoltageOut(0);

        spinCurrentAmps = spinMotorLeft.getSupplyCurrent();
        spinVoltage = spinMotorLeft.getMotorVoltage();
        spinVelocityRPS = spinMotorLeft.getVelocity();

        spinMotorRight.setControl(new Follower(spinMotorLeft.getDeviceID(), MotorAlignmentValue.Opposed));

        spinMotorRight.getConfigurator().apply(config);

        spinMotorLeft.getConfigurator().apply(config);
    }

    @Override
    public void spinRunVolts(double volts) {
        spinMotorLeft.setControl(spinVoltsRequest.withOutput(volts));
    }

    @Override
    public void setSpinPercentageOutput(double power) {
        spinMotorLeft.setControl(spinPowerRequest.withOutput(power));
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        inputs.isSpinMotorConnected =
            BaseStatusSignal.refreshAll(
                spinVoltage,
                spinCurrentAmps,
                spinVelocityRPS
            ).isOK();

        inputs.spinPower = UnitsConversion.voltsToPower(spinVoltage.getValueAsDouble());
        inputs.spinCurrentAmps = spinCurrentAmps.getValueAsDouble();
        inputs.spinVelocityRPS = spinVelocityRPS.getValueAsDouble();
        inputs.spinVoltage = spinVoltage.getValueAsDouble();
    }

}
