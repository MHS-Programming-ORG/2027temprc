package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.MotorArrangementValue;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class pivotSubsystem extends SubsystemBase{
    private final TalonFX motor1;
    private final TalonFX motor2;
    private final TalonFX motor3;
    private final TalonFX motor4;
    private final CANcoder eNcoder;
    private final MotionMagicVoltage m_request = new MotionMagicVoltage(0);
    
    public pivotSubsystem(int motor1ID, int motor2ID, int motor3ID, int motor4ID, int eNcoderID) {
        motor1 = new TalonFX(motor1ID);
        motor2 = new TalonFX(motor2ID);
        motor3 = new TalonFX(motor3ID);
        motor4 = new TalonFX(motor4ID);
        eNcoder = new CANcoder(eNcoderID);

        CANcoderConfiguration CANCoderfig = new CANcoderConfiguration();
        CANCoderfig.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive;
        eNcoder.getConfigurator().apply(CANCoderfig);

        TalonFXConfiguration leaderFig = new TalonFXConfiguration();
        leaderFig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        leaderFig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        leaderFig.Feedback.FeedbackRemoteSensorID = eNcoderID;
        leaderFig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
        leaderFig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        leaderFig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        leaderFig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = 1;
        leaderFig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 0;


        leaderFig.Slot0.kP = 90;
        leaderFig.Slot0.kD = 0.5;
        leaderFig.Slot0.kS = 0.3;
        leaderFig.MotionMagic.MotionMagicCruiseVelocity = 0.5;
        leaderFig.MotionMagic.MotionMagicAcceleration = 2;

        motor1.getConfigurator().apply(leaderFig);

        TalonFXConfiguration followFig = new TalonFXConfiguration();
        followFig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        motor2.getConfigurator().apply(followFig);
        motor3.getConfigurator().apply(followFig);
        motor4.getConfigurator().apply(followFig);
        motor2.setControl(new Follower(motor1ID, MotorAlignmentValue.Aligned));
        motor3.setControl(new Follower(motor1ID, MotorAlignmentValue.Opposed));
        motor4.setControl(new Follower(motor1ID, MotorAlignmentValue.Opposed));


    }
    
    public void setAngle(double degrees) {
        double safeDegrees = MathUtil.clamp(degrees, 0.0, 360.0);
        motor1.setControl(m_request.withPosition(safeDegrees/360));
    }

    public double getAngle() {
        StatusSignal<Angle> rotation = eNcoder.getPosition();
        return rotation.getValueAsDouble()*360;
    }

    //* */


    @Override
    public void periodic() {
        SmartDashboard.putNumber("CANCoder", getAngle());
    }
}
