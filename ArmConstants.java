package frc.robot.subsystems.arm; //N/A

import static edu.wpi.first.units.Units.Degrees; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/units/Units.html#Degrees
import static edu.wpi.first.units.Units.Radians; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/units/Units.html#Radians

import com.ctre.phoenix6.configs.CurrentLimitsConfigs; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/configs/CurrentLimitsConfigs.html
import com.ctre.phoenix6.configs.FeedbackConfigs; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/configs/FeedbackConfigs.html
import com.ctre.phoenix6.configs.MotionMagicConfigs; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/configs/MotionMagicConfigs.html
import com.ctre.phoenix6.configs.MotorOutputConfigs; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/configs/MotorOutputConfigs.html
import com.ctre.phoenix6.configs.MountPoseConfigs; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/configs/MountPoseConfigs.html
import com.ctre.phoenix6.configs.Pigeon2Configuration; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/configs/Pigeon2Configuration.html
import com.ctre.phoenix6.configs.Pigeon2FeaturesConfigs; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/configs/Pigeon2FeaturesConfigs.html
import com.ctre.phoenix6.configs.Slot0Configs; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/configs/Slot0Configs.html
import com.ctre.phoenix6.configs.TalonFXConfiguration; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/configs/TalonFXConfiguration.html
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/signals/FeedbackSensorSourceValue.html
import com.ctre.phoenix6.signals.GravityTypeValue; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/signals/GravityTypeValue.html
import com.ctre.phoenix6.signals.InvertedValue; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/signals/InvertedValue.html
import com.ctre.phoenix6.signals.NeutralModeValue; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/signals/NeutralModeValue.html
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/signals/StaticFeedforwardSignValue.html

public class ArmConstants {
	//An enum is a special data type in which it contains a SET group of contants
	public enum ArmPosition {
		START(Degrees.convertFrom(1.7962915026140858, Radians)),
		START_2(100.31445312526621194),
		HOLD(74.794921875185536919),
		LOAD(-86.01796875), 
		PICKUP(0.0),
		CORAL_L1(Degrees.convertFrom(-1.0461748973380072, Radians)),
		CORAL_L1_2(10.0),
		CORAL_L2(61.357),
		CORAL_L3(66.357),
		CORAL_L4(Degrees.convertFrom(1.1213399559444037, Radians)-2),
		ALGAE_L2(-36.669),
		ALGAE_L3(-36.669),
		ALGAE_PROCESSOR(0.0),
		ALGAE_NET(0.0),
		ALGAE_HOLD(-10.0),
		FACE_UP(90.0),
		CLIMB(-16.0);

		public final double value;

		private ArmPosition(double value) {
			this.value = value;
		}
	}

	public static final double pivotSkipTolerance = 5.0; //How much error can the pigeon and encoder values have to deduce that the pivot encoder has skipped? 
	public static final double pivotSyncVelocityTolerance = 1.0; 

	public static final double coralVoltage = 2.5;//How much voltage should be given to the coral wheels when intaking coral?
	public static final double coralHoldVoltage = 0.2; //How much voltage should be given to the coral wheels when coral is being held?
	public static final double algaeVoltage = 5.0; //How much voltage should be given to the algae wheels when intaking algae?
	public static final double algaeHoldVoltage = 1.5; //How much voltage should be given to the algae wheels when holding algae?

	public static final double minSensorDistance = 30; //How far should the minimum distance the sensor senses between it and the nearest object to say that there is coral in the arm
	public static final double algaeGrabCurrent = 50.0;

	public static final double pivotTolerance = 2.0;
	public static final TalonFXConfiguration pivotConfig = new TalonFXConfiguration()
			.withCurrentLimits(new CurrentLimitsConfigs() 
			/*Allows us to chain multiple methods related to limits on the current, or limiting how much power we draw from the power source, battery(supply), or how much is allocated (stator)*/
					.withStatorCurrentLimitEnable(true) //Lets us to set limits on the Stator current, or how much we allocate to the pivot motor
					.withStatorCurrentLimit(120)) //We set the amount of amps the motor can get as 120, its also the default value
			.withFeedback(new FeedbackConfigs() 
			/*Allows us to chain multiple methods related to feedback*/
					.withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor) //Defines which sensor we are using to get data, in this case its the rotor sensor (default). 
					.withSensorToMechanismRatio(25.0 * 54.0 / 18.0)) //How many times the sensor rotates to the mechanism movement of 1
			.withMotionMagic(new MotionMagicConfigs()
			/*Allows us to chain multiple methods related to Motion Magic*/
					.withMotionMagicAcceleration(3.0) //The maximum acceleration that the motor can get to, 3 rotations per second squared, this prevents sudden spikes in speed and helps with slow ramping up
					.withMotionMagicCruiseVelocity(3.0)//The maximum velocity the motor can get to is 3 rotations per second, this acts as a speed cap just like speed limits in the real world
					.withMotionMagicJerk(10)) //The maximum change in acceleration that the motor can get, 10 rotations per second cubed, allowing for smoother acceleration and deceleration
					//.withMotionMagicExpo_kV(1.3346 * 2 * Math.PI)
					//.withMotionMagicExpo_kA(5 * 0.043126 * 2 * Math.PI))
			.withMotorOutput(new MotorOutputConfigs() 
			/*Allows us to chain multiple methods related to what the motor outputs*/
					.withInverted(InvertedValue.Clockwise_Positive) /*When the inverted value is positive the motor should move in a clockwise direction, if it said InvertedValue.CounterClockwise_Positive then it would go in a counterclockwise direction. 
					This just ensures that our motors are going to be turning in the direction we want them to.*/
					.withNeutralMode(NeutralModeValue.Coast)) //How will the motor act when power is removed? Coast: It will continue to free-spin. Brake: It will resist movement.
			.withSlot0(new Slot0Configs() //Allows us to chain multiple methods related gains or the PID values for a closed loop
					.withGravityType(GravityTypeValue.Arm_Cosine) //How to define how gravity affects our value we get in real life and how PID is going to compensate for it? 
					// Arm_Cosine is used for rotating mechanisms, angles. Elevator_Static is for constant gravity such as up.
					.withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign) 
					/*Static Feedforward tries to compensate for the initial energy needed to get something to move.
					 Its harder moving a cart when its still then when its already moving, right? That's cause there is still static friction. We determine how to overcome that here. 
					 Either using velocitysign, feedforward is applied based on direction of movement, or closedlooperror sign, feedforward is applied based on distance from the targetposition.*/
					.withKS(0.17122)/*Static Feedforward tries to compensate for the initial energy needed to get something to move.
					 Its harder moving a cart when its still then when its already moving, right? That's cause there is still static friction*/
					.withKV(1.3346 * 2 * Math.PI) //This gain tries to maintain a desired velocity, no matter the situation. If its going up a ramp, more voltage will be added. If its going down the ramp, less voltage will be given
					.withKA(0.043126 * 2 * Math.PI) //This gain tries to counteract inertia and provide a steady acceleration when changing speed
					.withKG(0.35816)//This gain tries to counteract gravity's role and maintains the same position throughout.
					.withKP(10.0) //Proportional calculates the output for the difference between the current state and the desired state, and can be used to react in real time.
					.withKI(0.0) // Integral tracks slight differences that accumulate over time and gets the robot back on the right track. The integral measures the steady state error or the difference once the Proportional part of PID has settled down. The greater the error the greater the response. 
					.withKD(0.0)); //Derivative is a “stopper” for any action which may exceed the target position in the future. It measures the rate at which the error is decreasing or increasing. 

	public static final TalonFXConfiguration algaeConfig = new TalonFXConfiguration()
			.withCurrentLimits(new CurrentLimitsConfigs()
			/*Allows us to chain multiple methods related to limits on the current, or limiting how much power we draw from the power source, battery(supply), or how much is allocated (stator)*/
					.withSupplyCurrentLimitEnable(true)//Lets us to set limits on the Stator current, or how much we allocate to the pivot motor
					.withSupplyCurrentLimit(20))//We set the amount of amps the motor can get as 20
			.withMotorOutput(new MotorOutputConfigs()
			/*Allows us to chain multiple methods related to what the motor outputs*/
					.withInverted(InvertedValue.CounterClockwise_Positive)/*When the inverted value is positive the motor should move in a clockwise direction, if it said InvertedValue.CounterClockwise_Positive then it would go in a counterclockwise direction. 
					This just ensures that our motors are going to be turning in the direction we want them to.*/
					.withNeutralMode(NeutralModeValue.Brake));//How will the motor act when power is removed? Coast: It will continue to free-spin. Brake: It will resist movement.

	public static final TalonFXConfiguration coralConfig = new TalonFXConfiguration()
			.withCurrentLimits(new CurrentLimitsConfigs()
			/*Allows us to chain multiple methods related to limits on the current, or limiting how much power we draw from the power source, battery(supply), or how much is allocated (stator)*/
					.withSupplyCurrentLimitEnable(true)//Lets us to set limits on the Stator current, or how much we allocate to the pivot motor
					.withSupplyCurrentLimit(20))//We set the amount of amps the motor can get as 20
			.withMotorOutput(new MotorOutputConfigs()
			/*Allows us to chain multiple methods related to what the motor outputs*/
					.withInverted(InvertedValue.Clockwise_Positive)/*When the inverted value is positive the motor should move in a clockwise direction, if it said InvertedValue.CounterClockwise_Positive then it would go in a counterclockwise direction. 
					This just ensures that our motors are going to be turning in the direction we want them to.*/
					.withNeutralMode(NeutralModeValue.Brake));//How will the motor act when power is removed? Coast: It will continue to free-spin. Brake: It will resist movement.

	public static final Pigeon2Configuration pigeonConfig = new Pigeon2Configuration()
			.withMountPose(new MountPoseConfigs()
			//Allows you to define the orientation of the Pigeon2 IMU
					.withMountPosePitch(0.3402736485004425) //Pitch, left and right
					.withMountPoseRoll(-3.0151336193084717) //Roll, side to side
					.withMountPoseYaw(1.4677470922470093)) //Yaw, up and down
			.withPigeon2Features(new Pigeon2FeaturesConfigs()
			//These configs allow the user to enable or disable various aspects of the Pigeon2.
					.withDisableNoMotionCalibration(false) //Disables using the no-motion calibration feature (false is the default value). If it were true it would automatically calibrate sensors when motor is stationary.
					.withDisableTemperatureCompensation(false)//Disables using the temperature compensation feature.(false is the default value)
					.withEnableCompass(false)); //Turns on or off the magnetometer fusing for 9-axis. FRC users are not recommended to turn this on, as the magnetic influence of the robot will likely negatively affect the performance of the Pigeon2.


}
