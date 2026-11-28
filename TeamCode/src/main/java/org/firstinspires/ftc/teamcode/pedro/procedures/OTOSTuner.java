package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.Arrays;
import java.util.List;

public class OTOSTuner extends Procedure {
    public OTOSTuner() {
        super("OTOS Tuner", "A procedure for tuning the OTOS localizer.");
    }

    @Override
    public void run() throws InterruptedException {
        Inputs inputs = inputs("Setup", "Set OTOS HardwareMap Name");
        Inputs.Field<String> name = inputs.s("HardwareMap Name").withDefault("optical_odometry");
        awaitInputs(inputs);

        Inputs scalar = inputs(
                "Scalar Identification",
                "Set the distance you will push your robot forward in inches and the number of full rotations for the angular test"
        );
        Inputs.Field<Double> distance = scalar.d("Distance to push robot").withDefault(48.0);
        Inputs.Field<Integer> turns = scalar.i("Full rotations").withDefault(10);
        awaitInputs(scalar);

        if (!(distance.get() > 0.0)) {
            abort("Enter a positive push distance in inches.");
            return;
        }
        if (turns.get() <= 0) {
            abort("Enter a positive number of full rotations.");
            return;
        }

        Double angularScalar = runOpMode(new OTOSAngularScalar(name.get(), turns.get()));
        if (angularScalar == null) {
            abort("Angular FAILED (recorded 0 degrees). Make sure Total Heading counts up on Driver Station before pressing Stop.");
            return;
        }

        Double linearScalar = runOpMode(new OTOSLinearScalar(name.get(), distance.get()));
        if (linearScalar == null) {
            abort("Linear FAILED (recorded 0 mm). Make sure X (mm) counts up on Driver Station before pressing Stop.");
            return;
        }

        List<Double> offsets = runOpMode(new OTOSOffsets(name.get(), linearScalar, angularScalar));
        if (offsets == null) {
            abort("Offset stage ended without a saved pose. Rotate the robot 180 degrees about the robot center, then press Stop.");
            return;
        }

        result("name", name.get());
        result("linearScalar", linearScalar);
        result("angularScalar", angularScalar);
        result("xOffset", offsets.get(0));
        result("yOffset", offsets.get(1));

        code(Language.JAVA, "public static OTOSConfig localizerConfig = new OTOSConfig(c -> {\n" +
                "    c.name.set(\"" + name.get() + "\");\n" +
                "    c.linearScalar.set(" + linearScalar + ");\n" +
                "    c.angularScalar.set(" + angularScalar + ");\n" +
                "    c.offset.set(new Pose(" + offsets.get(0) + ", " + offsets.get(1) + ", Math.PI));\n" +
                "    c.linearUnit.set(DistanceUnit.INCH);\n" +
                "});");
    }
}

class OTOSLinearScalar extends TuningOpMode<Double> {
    String name;
    double distance;

    public OTOSLinearScalar(String name, double distance) {
        super("Linear Scalar Identification",
                "Determines the linear scalar for the OTOS localizer. \n"
                        + "Push your robot forward " + distance + " inches, stop moving, then press Stop",
                true);
        this.name = name;
        this.distance = distance;
    }

    @Override
    protected Double runTuningOpMode() {
        SparkFunOTOS otos = hardwareMap.get(SparkFunOTOS.class, name);
        otos.setLinearUnit(DistanceUnit.MM);
        otos.setAngularUnit(AngleUnit.DEGREES);
        otos.setLinearScalar(1.0f);
        otos.setAngularScalar(1.0f);
        otos.setOffset(new SparkFunOTOS.Pose2D(0, 0, 0));
        otos.calibrateImu();
        otos.resetTracking();

        double lastX = 0.0;

        waitForStart();
        while (!isStopRequested()) {
            SparkFunOTOS.Pose2D position = otos.getPosition();
            if (Math.abs(position.x) > 0.01) {
                lastX = position.x;
            }
            telemetry.addData("X (mm)", "%.2f", position.x);
            telemetry.addData("Saved X (mm)", "%.2f", lastX);
            telemetry.addData("Y (mm)", "%.2f", position.y);
            telemetry.update();
        }

        if (Math.abs(lastX) <= 1e-9) {
            return null;
        }

        return Math.abs((distance * 25.4) / lastX);
    }
}

class OTOSAngularScalar extends TuningOpMode<Double> {
    String name;
    int turns;
    double targetDegrees;

    public OTOSAngularScalar(String name, int turns) {
        super("Angular Scalar Identification",
                "Determines the angular scalar for the OTOS localizer. \n"
                        + "Spin your robot " + turns + " full rotations, stop moving, then press Stop",
                true);
        this.name = name;
        this.turns = turns;
        this.targetDegrees = turns * 360.0;
    }

    @Override
    protected Double runTuningOpMode() {
        SparkFunOTOS otos = hardwareMap.get(SparkFunOTOS.class, name);
        otos.setLinearUnit(DistanceUnit.MM);
        otos.setAngularUnit(AngleUnit.DEGREES);
        otos.setLinearScalar(1.0f);
        otos.setAngularScalar(1.0f);
        otos.setOffset(new SparkFunOTOS.Pose2D(0, 0, 0));
        otos.calibrateImu();
        otos.resetTracking();

        waitForStart();

        double prevHeading = otos.getPosition().h;
        double totalHeading = 0.0;

        while (!isStopRequested()) {
            double currentHeading = otos.getPosition().h;
            double delta = currentHeading - prevHeading;
            if (delta > 180.0) delta -= 360.0;
            if (delta < -180.0) delta += 360.0;
            totalHeading += delta;
            prevHeading = currentHeading;

            telemetry.addData("Total Heading (deg)", "%.2f", totalHeading);
            telemetry.addData("Target (deg)", "%.2f", targetDegrees);
            telemetry.update();
        }

        if (Math.abs(totalHeading) <= 1e-9) {
            return null;
        }

        return Math.abs(targetDegrees / totalHeading);
    }
}

class OTOSOffsets extends TuningOpMode<List<Double>> {
    String name;
    double linearScalar, angularScalar;

    public OTOSOffsets(String name, double linearScalar, double angularScalar) {
        super("OTOS Offset Identification",
                "Automatically identifies the X/Y offset for your OTOS localizer. \n"
                        + "Rotate the robot 180 degrees counterclockwise about the robot center without translating it, stop moving, then press Stop",
                true);
        this.name = name;
        this.linearScalar = linearScalar;
        this.angularScalar = angularScalar;
    }

    @Override
    protected List<Double> runTuningOpMode() {
        SparkFunOTOS otos = hardwareMap.get(SparkFunOTOS.class, name);
        otos.setLinearUnit(DistanceUnit.INCH);
        otos.setAngularUnit(AngleUnit.DEGREES);
        otos.setLinearScalar((float) linearScalar);
        otos.setAngularScalar((float) angularScalar);
        otos.setOffset(new SparkFunOTOS.Pose2D(0, 0, 0));
        otos.calibrateImu();
        otos.resetTracking();

        SparkFunOTOS.Pose2D lastPos = null;

        waitForStart();

        while (!isStopRequested()) {
            SparkFunOTOS.Pose2D position = otos.getPosition();
            if (Math.abs(position.x) > 0.0001 || Math.abs(position.y) > 0.0001) {
                lastPos = position;
            }
            telemetry.addData("Heading (deg)", "%.2f", position.h);
            telemetry.addData("X (in)", "%.3f", position.x);
            telemetry.addData("Y (in)", "%.3f", position.y);
            telemetry.update();
        }

        if (lastPos == null) {
            return null;
        }

        return Arrays.asList(lastPos.x / 2.0, lastPos.y / 2.0);
    }
}
