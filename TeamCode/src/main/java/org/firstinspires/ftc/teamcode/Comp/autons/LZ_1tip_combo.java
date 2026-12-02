package org.firstinspires.ftc.teamcode.Comp.autons;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant; // MJD
import static com.pedropathing.ivy.commands.Commands.lazy; // MJD
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil; // MJD
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime; // MJD

import org.firstinspires.ftc.teamcode.Comp.Hardware.Robot;
import org.firstinspires.ftc.teamcode.Comp.Hardware.ScorePoses;
import org.firstinspires.ftc.teamcode.Comp.pedro.Constants;

@Autonomous (name = "LZ_1tip_combo", group = "")
public class LZ_1tip_combo extends OpMode {

    Robot robot = new Robot();
    private TelemetryManager telemetryM;
    public static final PoseFactory pf = PoseFactory.degrees();
    private final ElapsedTime spinTimer = new ElapsedTime(); // MJD
    private static final double HIVE_VERIFY_MAX_SEC = 1.5;
    private static final double ALIGN_AUTO_TOL_DEG = 2.0; // MJD: the LT aim is done when the launcher is within this many degrees of the tag
    private static final double ALIGN_AUTO_MAX_MS = 1000.0; // MJD: never spend longer than this turning to the tag

    public static final Pose flowerBack = pf.of(46,119,90);
    public static final Pose flwrpickup = pf.of(46,129,90);


    public Path Score1(){
        return Paths.line(AutonBase.LZstartPose,AutonBase.LZscoreCenterPose).linear(AutonBase.LZstartPose,AutonBase.LZscoreCenterPose);
    }

   public Path Flower2pickup(){
       return Paths.line(AutonBase.LZscoreCenterPose,flowerBack).linear(AutonBase.LZscoreCenterPose,flowerBack);
   }

   public Path flwrpickup1(){
        return Paths.line(flowerBack,flwrpickup).constant(flowerBack);
   }

   public Path backup(){
        return Paths.line(flwrpickup,flowerBack).constant(flowerBack);
   }

   public Path Score2(){
        return Paths.line(flowerBack,ScorePoses.ScorePoseLT()).linear(flowerBack,ScorePoses.ScorePoseLT());
   }

   public Path park(){
        return Paths.line(ScorePoses.ScorePoseLT(),AutonBase.LZparkPose).linear(ScorePoses.ScorePoseLT(),AutonBase.LZparkPose);
   }

    protected Command cmdAimAtTag() { // MJD
        return lazy(() -> { // MJD
            if (!robot.limelight.hasClosestTag()) { // MJD
                return instant(() -> {
                }); // MJD: no tag seen, keep the path heading
            } // MJD
            final double[] tag = robot.limelight.getClosestTagField(); // MJD
            Pose cur = robot.driveTrain.getPose(); // MJD
            Pose aimed = new Pose(cur.x(), cur.y(), robot.autoAlign.desiredHeading(cur, tag)); // MJD: same spot, new heading
            //return robot.driveTrain.cmdHoldPos(aimed).raceWith(waitUntil(...)).raceWith(waitMs(...));   // MJD: old. hold() finishes instantly, so the race ended at once and the volley started before the robot had turned
            return sequential( // MJD: start the hold, THEN wait for the turn
                    robot.driveTrain.cmdHoldPos(aimed), // MJD
                    waitUntil(() -> Math.abs(robot.autoAlign.headingErrorDeg(robot.driveTrain.getPose(), tag)) <= ALIGN_AUTO_TOL_DEG) // MJD
            ).raceWith(waitMs(ALIGN_AUTO_MAX_MS)); // MJD
        }); // MJD
    } // MJD

    protected Command cmdRunComb(){
        return sequential(
                waitUntil(() -> robot.limelight.isHiveTipped()),
                robot.driveTrain.cmdAtFollow(Score1()),
                robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER),
                robot.cmdCeaseFireSequence(),
                robot.driveTrain.cmdAtFollow(Flower2pickup()),
                robot.driveTrain.cmdAtFollow(flwrpickup1()),
                robot.driveTrain.cmdAtFollow(backup()),
                robot.driveTrain.cmdAtFollow(Score2()),
                waitUntil(()-> robot.limelight.isSideTagSeen() || spinTimer.seconds() > HIVE_VERIFY_MAX_SEC),
                conditional(
                        () -> robot.limelight.isSideTagSeen(),
                        robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER),
                        instant(()-> {

                        })
                ),
                robot.cmdCeaseFireSequence(),
                robot.driveTrain.cmdAtFollow(park())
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
        robot.driveTrain.cmdOpmodestartPose(AutonBase.LZstartPose);

    }

    @Override
    public void init_loop() {
    robot.init_loop();

    }


    @Override
    public void start() {
        robot.start();
        robot.launcher.cmdLauncherForward();
        robot.intake.cmdIntakeForward();
        auto = cmdRunComb();
        schedule(auto);
    }


    @Override
    public void loop() {
        robot.loop();
        Scheduler.execute();
        telemetryM.addData("pose", robot.driveTrain.getPose());
        telemetryM.addData("auto running", auto.isScheduled());
        telemetryM.addData("hive state", robot.limelight.getHiveState()); // MJD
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
