package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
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

    /* Allowed range. Soft limits on the motor enforce it even if code asks for more. */
    public static final double kMinDegrees = 0.0;
    public static final double kMaxDegrees = 140.0;

    /* Default PID gains (units: volts per rotation of the pivot). Tune live on the dashboard
       under Pivot/kP, kI, kD, kS, kV, kG; copy good values back here when done. */
    // kV: volts per (pivot rotation/s). Kraken ~0.12 V per motor rps x 201:1 gearing = ~24.
    private static final double kP = 90, kI = 0, kD = 0.5, kS = 0.3, kV = 24, kG = 0;
    private double[] m_lastGains = {kP, kI, kD, kS, kV, kG};
    private double m_targetDegrees = 0;
    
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
        leaderFig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = kMaxDegrees / 360.0;
        leaderFig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = kMinDegrees / 360.0;


        leaderFig.Slot0.kP = kP;
        leaderFig.Slot0.kI = kI;
        leaderFig.Slot0.kD = kD;
        leaderFig.Slot0.kS = kS;
        leaderFig.Slot0.kV = kV;
        // kG: volts to hold against gravity. 0 while nothing is attached. Once there's an arm,
        // set GravityType to Arm_Cosine (needs 0 deg = horizontal) and tune kG.
        leaderFig.Slot0.kG = kG;
        // Gearing is about 201:1 (measured), so motor free speed is ~0.5 pivot rotations/s.
        // Run near max: 0.45 rot/s = 162 deg/s (~11 V of the 12 V available).
        leaderFig.MotionMagic.MotionMagicCruiseVelocity = 0.45;
        leaderFig.MotionMagic.MotionMagicAcceleration = 1.5;

        // Safety: cap current so a wrong setting stalls weakly instead of breaking the shaft.
        leaderFig.CurrentLimits.StatorCurrentLimit = 30;
        leaderFig.CurrentLimits.StatorCurrentLimitEnable = true;
        motor1.getConfigurator().apply(leaderFig);

        TalonFXConfiguration followFig = new TalonFXConfiguration();
        followFig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        followFig.CurrentLimits.StatorCurrentLimit = 30;
        followFig.CurrentLimits.StatorCurrentLimitEnable = true;
        motor2.getConfigurator().apply(followFig);
        motor3.getConfigurator().apply(followFig);
        motor4.getConfigurator().apply(followFig);
        m_leaderID = motor1ID;
        // Pivot/Use f2, f3, f4 on the dashboard switch a follower off (it coasts).
        SmartDashboard.putBoolean("Pivot/Use f2", true);
        SmartDashboard.putBoolean("Pivot/Use f3", true);
        SmartDashboard.putBoolean("Pivot/Use f4", true);
        applyFollowers(new boolean[]{true, true, true});

        // Put the gains on the dashboard so they can be edited live.
        SmartDashboard.putNumber("Pivot/kP", kP);
        SmartDashboard.putNumber("Pivot/kI", kI);
        SmartDashboard.putNumber("Pivot/kD", kD);
        SmartDashboard.putNumber("Pivot/kS", kS);
        SmartDashboard.putNumber("Pivot/kV", kV);
        SmartDashboard.putNumber("Pivot/kG", kG);


    }
    
    private int m_leaderID;
    private boolean[] m_useFollowers = {true, true, true};

    private void applyFollowers(boolean[] use) {
        m_useFollowers = use;
        TalonFX[] f = {motor2, motor3, motor4};
        // Checked with per-motor current on the robot 2026-12-15: motor 12 Aligned,
        // motors 9 and 11 Opposed (each fought the others at the current limit when Aligned).
        MotorAlignmentValue[] dir = {MotorAlignmentValue.Aligned, MotorAlignmentValue.Opposed, MotorAlignmentValue.Opposed};
        for (int i = 0; i < 3; i++) {
            if (use[i]) f[i].setControl(new Follower(m_leaderID, dir[i]));
            else f[i].setControl(new CoastOut());
        }
    }

    public void setAngle(double degrees) {
        m_targetDegrees = MathUtil.clamp(degrees, kMinDegrees, kMaxDegrees);
        motor1.setControl(m_request.withPosition(m_targetDegrees / 360));
    }

    /** Move the target up or down from where it is now (clamped to the allowed range). */
    public void nudge(double degrees) {
        setAngle(m_targetDegrees + degrees);
    }

    public double getAngle() {
        StatusSignal<Angle> rotation = eNcoder.getPosition();
        return rotation.getValueAsDouble()*360;
    }

    //* */


    @Override
    public void periodic() {
        // Skip when the pivot CANcoder isn't on the bus: reading a missing device
        // reports an error every loop, which stalled the robot loop.
        if (eNcoder.isConnected()) {
            SmartDashboard.putNumber("CANCoder", getAngle());
        }
        SmartDashboard.putNumber("Pivot/Target", m_targetDegrees);
        // Per-motor current: if one motor fights the others, all read high while the pivot doesn't move.
        SmartDashboard.putNumber("Pivot/Current leader (A)", motor1.getStatorCurrent().getValueAsDouble());
        SmartDashboard.putNumber("Pivot/Current f2 (A)", motor2.getStatorCurrent().getValueAsDouble());
        SmartDashboard.putNumber("Pivot/Current f3 (A)", motor3.getStatorCurrent().getValueAsDouble());
        SmartDashboard.putNumber("Pivot/Current f4 (A)", motor4.getStatorCurrent().getValueAsDouble());

        boolean[] use = {SmartDashboard.getBoolean("Pivot/Use f2", true),
            SmartDashboard.getBoolean("Pivot/Use f3", true), SmartDashboard.getBoolean("Pivot/Use f4", true)};
        if (!java.util.Arrays.equals(use, m_useFollowers)) applyFollowers(use);

        // Live PID tuning: apply new gains only when a dashboard value changes.
        double[] g = {
            SmartDashboard.getNumber("Pivot/kP", kP), SmartDashboard.getNumber("Pivot/kI", kI),
            SmartDashboard.getNumber("Pivot/kD", kD), SmartDashboard.getNumber("Pivot/kS", kS),
            SmartDashboard.getNumber("Pivot/kV", kV), SmartDashboard.getNumber("Pivot/kG", kG)};
        if (!java.util.Arrays.equals(g, m_lastGains)) {
            m_lastGains = g;
            motor1.getConfigurator().apply(new Slot0Configs()
                .withKP(g[0]).withKI(g[1]).withKD(g[2]).withKS(g[3]).withKV(g[4]).withKG(g[5]));
        }
    }
}
