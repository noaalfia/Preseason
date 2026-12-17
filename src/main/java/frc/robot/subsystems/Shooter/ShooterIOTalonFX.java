package frc.robot.subsystems.Shooter;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityDutyCycle;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import frc.lib.utils.MotorUtils.UnitsConversion;
import frc.robot.Constants.ShooterConstants;

public class ShooterIOTalonFX implements ShooterIO{
    private final TalonFX rightMaster;
    private final TalonFX rightSlave;

    private final TalonFX leftMaster;
    private final TalonFX leftSlave;
    
    private final VelocityDutyCycle rightShootVelocityRequest;
    private final VoltageOut rightShootVoltageRequest;
    private final DutyCycleOut rightShootPowerRequest;

    private final VelocityDutyCycle leftShootVelocityRequest;
    private final VoltageOut leftShootVoltageRequest;
    private final DutyCycleOut leftShootPowerRequest;
    
    private double rightVelocitySetpoint = 0;
    private double leftVelocitySetpoint = 0;
    
    private final TalonFXConfiguration configRight;
    private final TalonFXConfiguration configLeft;
    
    public ShooterIOTalonFX() {
        rightMaster = new TalonFX(ShooterConstants.RIGHT_MASTER_ID);
        rightSlave = new TalonFX(ShooterConstants.RIGHT_SLAVE_ID);
        leftMaster = new TalonFX(ShooterConstants.LEFT_MASTER_ID);
        leftSlave = new TalonFX(ShooterConstants.LEFT_SLAVE_ID);

        Slot0Configs pidConfigRight = new Slot0Configs()
            .withKP(ShooterConstants.RIGHT_KP)
            .withKI(ShooterConstants.RIGHT_KI)
            .withKD(ShooterConstants.RIGHT_KD)
            .withKS(ShooterConstants.KS)
            .withKV(ShooterConstants.KV)
            .withKA(ShooterConstants.KA);

        Slot0Configs pidConfigLeft = new Slot0Configs()
            .withKP(ShooterConstants.LEFT_KP)
            .withKI(ShooterConstants.LEFT_KI)
            .withKD(ShooterConstants.LEFT_KD)
            .withKS(ShooterConstants.KS)
            .withKV(ShooterConstants.KV)
            .withKA(ShooterConstants.KA);

        CurrentLimitsConfigs currentLimitsConfig = new CurrentLimitsConfigs();
        currentLimitsConfig.StatorCurrentLimit = ShooterConstants.STATOR_CURRENT_LIMIT;
        currentLimitsConfig.SupplyCurrentLimit = ShooterConstants.SUPPLY_CURRENT_LIMIT;
        currentLimitsConfig.SupplyCurrentLowerLimit = ShooterConstants.SUPPLY_CURRENT_LOWER_LIMIT; 

        configRight = new TalonFXConfiguration().withSlot0(pidConfigRight)
                                                .withCurrentLimits(currentLimitsConfig)
                                                .withMotorOutput(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Coast));

        configLeft = new TalonFXConfiguration().withSlot0(pidConfigLeft)
                                                .withCurrentLimits(currentLimitsConfig).withMotorOutput(
                                                    new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Coast)
                                                );

        configLeft.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        rightShootVelocityRequest = new VelocityDutyCycle(0);
        rightShootPowerRequest = new DutyCycleOut(0);
        rightShootVoltageRequest = new VoltageOut(0);

        leftShootVelocityRequest = new VelocityDutyCycle(0);
        leftShootPowerRequest = new DutyCycleOut(0);
        leftShootVoltageRequest = new VoltageOut(0);
     
        rightSlave.setControl(new Follower(rightMaster.getDeviceID(), MotorAlignmentValue.Opposed));
        leftSlave.setControl(new Follower(leftMaster.getDeviceID(), MotorAlignmentValue.Opposed));
        
        rightMaster.getConfigurator().apply(configRight);
        leftMaster.getConfigurator().apply(configLeft);

    }

    //Right Shooter
    @Override
    public void setRightShootPower(double power) {
        rightMaster.setControl(rightShootPowerRequest.withOutput(power));

    }

    @Override
    public void setRightShootVelocity(double velocity) {
        rightMaster.setControl(rightShootVelocityRequest.withVelocity(velocity));
        this.rightVelocitySetpoint = velocity;

    }  

    @Override
    public void runRightShootVolts(double voltage) {
        rightMaster.setControl(rightShootVoltageRequest.withOutput(voltage));

    }

    @Override
    public boolean isRightShootAtSetPoint() {
        return Math.abs(rightVelocitySetpoint - rightMaster.getVelocity().getValueAsDouble()) < ShooterConstants.RIGHT_TOLERANCE;

    }

    @Override
    public void setLeftShootPower(double power) {
        leftMaster.setControl(leftShootPowerRequest.withOutput(power));

    }

    @Override
    public void setLeftShootVelocity(double velocity) {
        leftMaster.setControl(leftShootVelocityRequest.withVelocity(velocity));
        this.leftVelocitySetpoint = velocity;

    }  

    @Override
    public void runLeftShootVolts(double voltage) {
        leftMaster.setControl(leftShootVoltageRequest.withOutput(voltage));

    }

    @Override
    public boolean isLeftShootAtSetPoint() {
        return Math.abs(leftVelocitySetpoint - leftMaster.getVelocity().getValueAsDouble()) < ShooterConstants.LEFT_TOLERANCE;

    }

    @Override
    public void updateInputs(ShooterIOInputs inputs) {
        inputs.isRightShooterMotorConnected = BaseStatusSignal.refreshAll(
            rightMaster.getSupplyCurrent(),
            rightMaster.getMotorVoltage(),
            rightMaster.getVelocity(),
            rightMaster.getPosition()
        ).isOK();

        inputs.rightPower = UnitsConversion.voltsToPower(rightMaster.getMotorVoltage().getValueAsDouble());
        inputs.rightPositionRotations = rightMaster.getPosition().getValueAsDouble();
        inputs.rightCurrentAmps = rightMaster.getSupplyCurrent().getValueAsDouble();
        inputs.rightVoltage = rightMaster.getMotorVoltage().getValueAsDouble();
        inputs.rightVelocityRPS = rightMaster.getVelocity().getValueAsDouble();
        inputs.rightSetpointVelocity = rightVelocitySetpoint;

        inputs.isRightSlaveMotorConnected = BaseStatusSignal.refreshAll(
            rightSlave.getSupplyCurrent(),
            rightSlave.getMotorVoltage(),
            rightSlave.getVelocity()
        ).isOK();

        inputs.rightSlaveCurrentAmps = rightSlave.getSupplyCurrent().getValueAsDouble();
        inputs.rightSlaveVoltage = rightSlave.getMotorVoltage().getValueAsDouble();
        inputs.rightSlaveVelocityRPS = rightSlave.getVelocity().getValueAsDouble();
        inputs.rightSlavePower = UnitsConversion.voltsToPower(rightSlave.getMotorVoltage().getValueAsDouble());

        inputs.isLeftShooterMotorConnected = BaseStatusSignal.refreshAll(
            leftMaster.getSupplyCurrent(),
            leftMaster.getMotorVoltage(),
            leftMaster.getVelocity(),
            leftMaster.getPosition()
        ).isOK();

        inputs.leftPower = UnitsConversion.voltsToPower(leftMaster.getMotorVoltage().getValueAsDouble());
        inputs.leftPositionRotations = leftMaster.getPosition().getValueAsDouble();
        inputs.leftCurrentAmps = leftMaster.getSupplyCurrent().getValueAsDouble();
        inputs.leftVoltage = leftMaster.getMotorVoltage().getValueAsDouble();
        inputs.leftVelocityRPS = leftMaster.getVelocity().getValueAsDouble();
        inputs.leftSetpointVelocity = leftVelocitySetpoint;

        inputs.isLeftSlaveMotorConnected = BaseStatusSignal.refreshAll(
            leftSlave.getSupplyCurrent(),
            leftSlave.getMotorVoltage(),
            leftSlave.getVelocity()
        ).isOK();

        inputs.leftSlaveCurrentAmps = leftSlave.getSupplyCurrent().getValueAsDouble();
        inputs.leftSlaveVoltage = leftSlave.getMotorVoltage().getValueAsDouble();
        inputs.leftSlaveVelocityRPS = leftSlave.getVelocity().getValueAsDouble();
        inputs.leftSlavePower = UnitsConversion.voltsToPower(leftSlave.getMotorVoltage().getValueAsDouble());

    }

}