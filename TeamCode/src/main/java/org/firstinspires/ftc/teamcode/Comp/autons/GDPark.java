package org.firstinspires.ftc.teamcode.Comp.autons;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import static org.firstinspires.ftc.teamcode.Comp.autons.AutonBase.GDparkPose;
import static org.firstinspires.ftc.teamcode.Comp.autons.AutonBase.GDstartPose;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Comp.Hardware.Robot;

@Autonomous(name = "GDPark",group = "")
public class GDPark extends OpMode{
    Robot robot = new Robot();
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private TelemetryManager telemetryM;




    public static final PoseFactory pf = PoseFactory.degrees();
   /* private final Pose startPose = poseFactory.of(46, 7, 90);
    private final Pose endPose = poseFactory.of(15, 94, 90);

    */
    public static Pose CPparkpathPose = pf.of(24, 39, 0);

   public Path parkp() {
        return curve( GDstartPose, CPparkpathPose, GDparkPose).linear(GDstartPose, GDparkPose);
    }

    protected Command startToScore() {

        return sequential(
                robot.driveTrain.cmdAtFollow(parkp())
        );

    }

    private Command auto;



    @Override
    public void init() {
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        robot.hardwareMap = hardwareMap;
        robot.telemetry = telemetry;
        robot.init();
        Scheduler.reset();
        robot.driveTrain.cmdOpmodestartPose(GDstartPose);

    }


    @Override
    public void init_loop() {
        robot.init_loop();

    }


    @Override
    public void start() {
        robot.start();
        robot.setAutoRpmEnabled(AutonBase.AUTON_AUTO_RPM); // MJD: distance-based launcher RPM
        auto = startToScore();
        schedule(auto);


    }

    @Override
    public void loop() {
        robot.loop();
        Scheduler.execute();
        telemetryM.addData("pose", robot.driveTrain.getPose());
        telemetryM.addData("auto running", auto.isScheduled());
        telemetryM.update();   // sends to Panels only

        // Driver Station: only the few things the drive team needs
        telemetry.addData("auto running", auto.isScheduled());
        telemetry.update();
    }


    @Override
    public void stop() {
        robot.stop();


    }
}
