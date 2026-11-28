package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import com.qualcomm.robotcore.hardware.ServoImpl;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import java.util.Map;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

@TeleOp(name = "BIOBUZZ Teleop", group = "Comps")
public class BIOBUZZ_Teleop extends OpMode {

    private DcMotor leftFront = null;
    private DcMotor rightFront = null;
    private DcMotor leftBack = null;
    private DcMotor rightBack = null;
    private DcMotorEx Intake = null;
    private DcMotorEx shooter1 = null;
    private DcMotorEx shooter2 = null;
    private ServoImplEx flowerArm = null;
    public SparkFunOTOS optical_odometry = null;
    
    // This is for anti jamming.
    ElapsedTime jamTimer = new ElapsedTime();
    boolean isJammed = false;
    ElapsedTime ejectionTimer = new ElapsedTime();

    // TUNING CONSTANTS (PLEASE ADJUST BASED ON FIELD TESTING).
    final double MAX_VELOCITY_TICKS = 2500.0; // Max speed in encoder ticks per second
    final double JAM_CURRENT_THRESHOLD = 4000.0; // Current limit in Milliamps (4.0 Amps)
    final double JAM_TIME_LIMIT = 0.25; // Seconds the motor must stall before it triggers an anti-jamming
    final double EJECTION_DURATION = 0.50; // Seconds the motor spits backward automatically
   
    // Set up a variable for each drive wheel to save power level for telemetry.
    double leftPower;
    double rightPower;
    double left2Power;
    double right2Power;
    
    double currentAmps = 0.0;
    double shooter1Amps = 0.0;
    double shooter2Amps = 0.0;
    
    final double ArmPosition0 = 0.5;
    final double ArmPosition90 = 0.5 + (90.0 / 300.0);
    final double TICKS_PER_REV = 28.0;
    public static double SHOOTER2_TARGET_RPM = 3700.0;
    public static double SHOOTER1_TARGET_RPM = 4700.0;
    
    double shooter1RPM = 0.0;
    double shooter2RPM = 0.0;

    public static PIDFCoefficients ShooterPIDF = new PIDFCoefficients(5.0, 0.0, 0.0, 11.7);

    //Code to run ONCE when the driver hits INIT.
    @Override
    public void init() {
        
        // Initialize the hardware variables.
        optical_odometry = hardwareMap.get(SparkFunOTOS.class, "optical_odometry");
        optical_odometry.setLinearUnit(DistanceUnit.MM);
        optical_odometry.setAngularUnit(AngleUnit.DEGREES);
        optical_odometry.setOffset(new SparkFunOTOS.Pose2D(0, 0, 0));
        optical_odometry.calibrateImu();
        optical_odometry.resetTracking();
        
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        Intake = hardwareMap.get(DcMotorEx.class, "Intake");
        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        flowerArm = hardwareMap.get(ServoImplEx.class, "flowerArm");
        
        leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Intake.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooter1.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, ShooterPIDF);
        shooter2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        
        // Reverse Motors for proper movement.
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        rightBack.setDirection(DcMotor.Direction.FORWARD);
        shooter1.setDirection(DcMotorEx.Direction.FORWARD);
        shooter2.setDirection(DcMotorEx.Direction.REVERSE);
        
        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain. As the robot stops much quicker.
         */
        leftFront.setZeroPowerBehavior(BRAKE);
        rightFront.setZeroPowerBehavior(BRAKE);
        leftBack.setZeroPowerBehavior(BRAKE);
        rightBack.setZeroPowerBehavior(BRAKE);

        //Tell the driver that initialization is complete.
        telemetry.addData("Status", "Initialized, Ready To Run");
        
    }

    //Code to run REPEATEDLY after the driver hits INIT, but before they hit START.
    @Override
    public void init_loop() {
    }

    
    //Code to run ONCE when the driver hits START.
    @Override
    public void start() {
    
    flowerArm.setPosition(ArmPosition0);

    }

    
    //Code to run REPEATEDLY after the driver hits START but before they hit STOP.
    @Override
    public void loop() {        
    
    // I used this because it wil be the most intuitive for the drivers.
    arcadeDrive(-gamepad1.left_stick_y, gamepad1.right_stick_x, gamepad1.left_stick_x);
    
    if (gamepad1.y) {
        flowerArm.setPosition(ArmPosition90);
    } 
    else if (gamepad1.b) {
        flowerArm.setPosition(ArmPosition0);
    }
        if (gamepad1.x) {
            shooter2.setVelocity((SHOOTER2_TARGET_RPM / 60.0) * TICKS_PER_REV);
        }
        else if (gamepad1.left_bumper) {
            shooter1.setVelocity((SHOOTER1_TARGET_RPM / 60.0) * TICKS_PER_REV);
        }
        else if (gamepad1.a) {
            shooter2.setVelocity(0.0);
            shooter2.setVelocity(0.0);
        }

        if (TICKS_PER_REV > 0.0) {
            shooter1RPM = (Math.abs(shooter1.getVelocity()) / TICKS_PER_REV) * 60.0;
            shooter2RPM = (Math.abs(shooter2.getVelocity()) / TICKS_PER_REV) * 60.0;
        }

        currentAmps = Intake.getCurrent(CurrentUnit.MILLIAMPS);
        shooter1Amps = shooter1.getCurrent(CurrentUnit.MILLIAMPS);
        shooter2Amps = shooter2.getCurrent(CurrentUnit.MILLIAMPS);
    
    /*
     * This grabs and outputs the position of the robot on the field to the driver station 
     * but will not work if it is being blocked by the camera view on the driver station.
     */
    SparkFunOTOS.Pose2D currentPosition = optical_odometry.getPosition();
    telemetry.addData("X Position (mm)", "%.2f", currentPosition.x);
    telemetry.addData("Y Position (mm)", "%.2f", currentPosition.y);
    telemetry.addData("Heading (deg)", "%.2f", currentPosition.h);
    
    // These are the Intake functions.
        if (gamepad1.right_trigger > 0.1) {
            // Scales velocity based on how hard you press the trigger.
            Intake.setVelocity(gamepad1.right_trigger * MAX_VELOCITY_TICKS); 
            
        } else if (gamepad1.left_trigger > 0.1) {
            Intake.setVelocity(-gamepad1.left_trigger * MAX_VELOCITY_TICKS); 
            
        }
        
    if (isJammed) {
            // State: Actively throwing the stuck item out.
            if (ejectionTimer.seconds() < EJECTION_DURATION) {
                Intake.setVelocity(-MAX_VELOCITY_TICKS);
            } else {
                isJammed = false;
            }
        } else {
            // State: Normal Operation.
            if (gamepad1.right_trigger > 0.1) {
                Intake.setVelocity(gamepad1.right_trigger * MAX_VELOCITY_TICKS);
                
                // Monitor for jams ONLY when actively trying to pull objects inward.
                if (currentAmps > JAM_CURRENT_THRESHOLD) {
                    if (jamTimer.seconds() > JAM_TIME_LIMIT) {
                        isJammed = true;
                        ejectionTimer.reset(); // Begin the reverse timer.
                    }
                } else {
                    jamTimer.reset(); // Current dropped below limit, keep resetting jam verification clock.
                }

            } else if (gamepad1.left_trigger > 0.1) {
                // Manual eject override.
                 Intake.setVelocity(-gamepad1.left_trigger * MAX_VELOCITY_TICKS);
                 jamTimer.reset();
            } else {
               
                Intake.setVelocity(0.0);
                jamTimer.reset();
            }
        }
    
    telemetry.addData("Intake Current Draw", "%.0f mA", currentAmps);
    telemetry.addData("Intake System Mode", isJammed ? " AUTO-EJECTING JAM" : "Normal Run");
    
    telemetry.addData("Shooter1 Speed", "%.0f RPM (%.0f mA)", shooter1RPM, shooter1Amps);
    telemetry.addData("Shooter2 Speed", "%.0f RPM (%.0f mA)", shooter2RPM, shooter2Amps);
    
        
    }
    
    //Code to run ONCE after the driver hits STOP.
    @Override
    public void stop() {   
    }
    void arcadeDrive(double forward, double rotate, double strafe) {
        leftPower = forward + strafe + rotate;
        rightPower = forward - strafe - rotate;
        left2Power = forward - strafe + rotate;
        right2Power = forward + strafe - rotate;
        
        
        //Send calculated power to Motors.
        leftFront.setPower(leftPower);
        rightFront.setPower(rightPower);
        leftBack.setPower(left2Power);
        rightBack.setPower(right2Power);

        }
}