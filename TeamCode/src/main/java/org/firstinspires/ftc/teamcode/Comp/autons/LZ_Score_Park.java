package org.firstinspires.ftc.teamcode.Comp.autons;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant; // MJD
import static com.pedropathing.ivy.commands.Commands.lazy;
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

@Autonomous(name = "LZ_Score_Park", group = "")
public class LZ_Score_Park extends OpMode {


    Robot robot = new Robot();
    private TelemetryManager telemetryM;
    private final ElapsedTime spinTimer = new ElapsedTime(); // MJD
    //private static final double SPINUP_WAIT_MAX_SEC = 4.0; // MJD: longest we wait for the launcher before firing anyway
    private static final double AUTO_LENGTH_SEC = 30.0; // MJD: length of the autonomous period
    private static final double PARK_TIME_LEFT_SEC = 2.0; // MJD: with this much time left we stop waiting and go park
    private final ElapsedTime autoTimer = new ElapsedTime(); // MJD: reset in start()
    public static final PoseFactory pf = PoseFactory.degrees();
    private static final double ALIGN_AUTO_TOL_DEG = 2.0; // MJD: the LT aim is done when the launcher is within this many degrees of the tag
    private static final double ALIGN_AUTO_MAX_MS = 1000.0; // MJD: never spend longer than this turning to the tag


    /*  Replaced these with calls to AutonBase poses

        public static Pose startpose = pf.of(56, 8, 90);
        public static Pose scorePose = pf.of(56, 25, 90);
        public static Pose parkpose = pf.of(10, 90, 90);
    */
    public static Pose CPparkpath = pf.of(24, 129, 270);

    public static Pose actualyScore = pf.of(37, 110, 130);

    public Path pth1Forward() {
        return Paths.line(AutonBase.LZstartPose, AutonBase.TopFrontFlowerPose).constant(AutonBase.TopFrontFlowerPose);
    }

    public Path pth1Score() {
        return Paths.line(AutonBase.TopFrontFlowerPose, ScorePoses.ScorePoseLT()).constant(ScorePoses.ScorePoseLT());
    }

    public Path pthPark() {
        return Paths.line(ScorePoses.ScorePoseLT(), AutonBase.LZparkPose).constant(AutonBase.LZparkPose);
    }
    /** MJD: seconds left in the autonomous period. */
    private double timeLeftSec() { // MJD
        return AUTO_LENGTH_SEC - autoTimer.seconds(); // MJD
    } // MJD
    // MJD: turn in place at the LT score pose so the launcher points at the closest hive tag, then fire.
    // Uses the last tag position the Limelight saw. If no tag has been seen yet it does nothing. Ends as soon as the
    // aim is within ALIGN_AUTO_TOL_DEG (so it costs nothing when the path heading is already right) or after ALIGN_AUTO_MAX_MS.
    //private boolean nearPickup() { // MJD: is the robot at the garden pickup pose
    //Pose p = robot.driveTrain.getPose(); // MJD
    //return Math.hypot(p.x() - AutonBase.GDpickupPose.x(), p.y() - AutonBase.GDpickupPose.y()) <= PICKUP_ARRIVE_IN; // MJD
    //} // MJD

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

    protected Command cmdScorePark() {

        return sequential( // MJD
                robot.driveTrain.cmdAtFollow(pth1Forward()), // move from beside flower to in front of it
                robot.driveTrain.cmdAtFollow(pth1Score()), // moves to side LT score pose
                // waitMs(10000), naj removed wait to replace with April tag check
                instant(() -> spinTimer.reset()), // MJD
                waitUntil(() -> robot.launcher.isLauncherAtSpeed() || spinTimer.seconds() > AutonBase.SPINUP_WAIT_MAX_SEC), // MJD), // MJD
                // waitUntil(() -> robot.limelight.isSideTagSeen() || spinTimer.seconds() > AutonBase.HIVE_VERIFY_MAX_SEC), // MJD),  //NAJ Tag Exp // MJD: wait up to 2 s to see the hive tag where it was
                waitUntil(() -> robot.limelight.isSideTagSeen() || timeLeftSec() < PARK_TIME_LEFT_SEC), // naj changed to waiting for the last 2 seconds left to auto to go park if no launch
               // instant(() -> spinTimer.reset()), // MJD
               conditional( // MJD
                        () -> robot.limelight.isSideTagSeen(),  //NAJ Tag Exp // MJD: upright = the hive did not tip
                        sequential(
                        cmdAimAtTag(),
                        robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER)), // MJD: launch what we picked up, from LB
                        instant(() -> {
                        }) // MJD: tipped or tag not seen, skip the launch
                ),
                instant(() -> spinTimer.reset()), // MJD
                 robot.driveTrain.cmdAtFollow(pthPark()),
                robot.cmdTripleThreatStop(),
                robot.driveTrain.cmdHoldPos(AutonBase.LZparkPose),
                robot.cmdStopIntakeFeeder()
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
        robot.setAutoRpmEnabled(AutonBase.AUTON_AUTO_RPM); // MJD: distance-based launcher RPM
        // robot.intake.cmdIntakeForward();
        robot.launcher.cmdLauncherForward();
        auto = cmdScorePark();
        schedule(auto);
        autoTimer.reset();


    }

    @Override
    public void loop() {
        robot.loop();
        Scheduler.execute();
        telemetryM.addData("pose", robot.driveTrain.getPose());
        telemetryM.addData("auto timer", autoTimer.seconds());
        telemetryM.addData("time left", timeLeftSec());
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
