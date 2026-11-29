package org.firstinspires.ftc.teamcode.Biobuzz.Auto.ivy;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;

import org.firstinspires.ftc.teamcode.Biobuzz.Sisteme.IntakeTransfer;
import org.firstinspires.ftc.teamcode.Biobuzz.Sisteme.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.Biobuzz.Sisteme.Turret.Turret;
import org.firstinspires.ftc.teamcode.Biobuzz.Sisteme.Turret.TurretConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Configurable
public class ivy_paths {

    public static Follower paths_follower;
    public static Turret paths_turret;
    public static IntakeTransfer paths_intakeTransfer;
    public static Shooter paths_shooter;
    public static ElapsedTime paths_pathTimer;


    public static Pose startPose,
            collectgarden,
            shootgarden,
            shootgardenControl1,
            collectflowerStart,
            collectflower,
            shootflowerStart,
            shootflower,
            collectflower2p1,
            collectflower2p1Control1,
            collectflower2p2Start,
            collectflower2p2,
            shootflower2Start,
            shootflower2,
            shootflower2Control1,
            shootflower2Control2,
            park,
            parkControl1;

    public static void initPathsAutoSolo(Follower follower, ElapsedTime pathTimer, IntakeTransfer  intakeTransfer, Shooter  shooter, Turret turret){
        paths_follower = follower;
        paths_pathTimer = pathTimer;
        paths_intakeTransfer =  intakeTransfer;
        paths_shooter =  shooter;
        paths_turret = turret;
    }

    public static void buildPoses() {
        PoseFactory poseFactory = PoseFactory.degrees();

        startPose = poseFactory.of(38, 8.5, 180);
        collectgarden = poseFactory.of(6.5, 8, 181);
        shootgarden = poseFactory.of(48, 118, -124.1597);
        shootgardenControl1 = poseFactory.of(29, 90, 0);
        collectflowerStart = poseFactory.of(48, 118, 90);
        collectflower = poseFactory.of(48, 130, 90);
        shootflowerStart = poseFactory.of(48, 128, 90);
        shootflower = poseFactory.of(52, 120, 90);
        collectflower2p1 = poseFactory.of(23, 46, 83.6598);
        collectflower2p1Control1 = poseFactory.of(28, 91, 0);
        collectflower2p2Start = poseFactory.of(23, 46, 180);
        collectflower2p2 = poseFactory.of(11, 47, 180);
        shootflower2Start = poseFactory.of(11, 47, 180);
        shootflower2 = poseFactory.of(41.528, 15.8433, 120);
        park = poseFactory.of(6.5669, 96.2308, 101.8859);
        parkControl1 = poseFactory.of(20.364, 30.6789, 0);
    }

    public static Path collectgarden() {
        return Paths.line(startPose, collectgarden).linear(startPose, collectgarden).with(Constants.foresightConfig.maxPathSpeed.at(0.3));
    }

    public static Path shootgarden() {
        return Paths.curve(collectgarden, shootgardenControl1, shootgarden).reverseTangent().with(Constants.foresightConfig.maxPathSpeed.at(0.9));
    }

    public static Path collectflower() {
        return Paths.line(collectflowerStart, collectflower).linear(collectflowerStart, collectflower).with(Constants.foresightConfig.maxPathSpeed.at(0.9));
    }

    public static Path shootflower() {
        return Paths.line(shootflowerStart, shootflower).linear(shootflowerStart, shootflower).with(Constants.foresightConfig.maxPathSpeed.at(0.9));
    }

    public static Path collectflower2p1() {
        return Paths.curve(shootflower, collectflower2p1Control1, collectflower2p1).reverseTangent().with(Constants.foresightConfig.maxPathSpeed.at(0.9));
    }

    public static Path collectflower2p2() {
        return Paths.line(collectflower2p2Start, collectflower2p2).linear(collectflower2p2Start, collectflower2p2).with(Constants.foresightConfig.maxPathSpeed.at(0.9));
    }

    public static Path shootflower2() {
        return Paths.curve(shootflower2Start, shootflower2Control1, shootflower2Control2, shootflower2).linear(shootflower2Start, shootflower2).with(Constants.foresightConfig.maxPathSpeed.at(0.9));
    }
    public static Path park() {
        return Paths.curve(shootflower2, parkControl1, park).tangent();
    }


    static Command init() {
        return sequential(
                instant(() -> {
                    TurretConstants.offset = 5;
                    Shooter.rpmOffset = - 20;
                    paths_shooter.state =  Shooter.State.RUNNING;
                    paths_intakeTransfer.RampaSus();
                    paths_intakeTransfer.Off();
                }),
                waitMs(2000)
        );
    }
    static Command shoot() {
        return sequential(
                waitMs(200),
                instant(() -> {
                    paths_intakeTransfer.RampaSus();
                    paths_intakeTransfer.Shoot();
                    paths_shooter.state = Shooter.State.SHOOTING;
                }),
                waitUntil(() -> paths_shooter.state != Shooter.State.SHOOTING)
        );
    }



    static Command collect(Path p, boolean flower, double wait){
        return sequential(
                instant(() -> {
                    paths_intakeTransfer.Collect();
                    if (flower)  paths_intakeTransfer.RampaJos();
                    else  paths_intakeTransfer.RampaSus();
                    paths_follower.follow(p);
                }),
                waitMs(wait)
        );
    }

    static Command goTo(Path p){
        return sequential(
        instant(() -> {
            paths_follower.follow(p);
        }),
                waitUntil(() -> !paths_follower.following())
        );
    }



    public static Command autoUpdate(){
        return sequential(
                    init(),
                    shoot(),
                    collect(collectgarden(), false, 2000),
                    goTo(shootgarden()),
                    shoot(),
                    collect(collectflower(), true, 1000),
                    goTo(shootflower()),
                    shoot(),
                    collect(collectflower2p1(), false, 0),
                    collect(collectflower2p2(), true, 1000),
                    goTo(shootflower2()),
                    shoot(),
                    goTo(park())
        );
    }
}