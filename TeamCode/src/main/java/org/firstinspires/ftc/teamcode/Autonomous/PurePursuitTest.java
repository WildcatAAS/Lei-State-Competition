package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.PurePursuit.Path;
import org.firstinspires.ftc.teamcode.PurePursuit.PurePursuiter;
import org.firstinspires.ftc.teamcode.PurePursuit.Waypoint;
import org.firstinspires.ftc.teamcode.subsystems.Drivebase;

@Autonomous
public class PurePursuitTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        Drivebase drive = new Drivebase(hardwareMap);
        PurePursuiter pursuiter = new PurePursuiter(drive::getPose, drive, telemetry, drive.getOdo());
        drive.resetHeading(0);

        double followRadius = 150;

        Path path = Path.getBuilder()
                .addWaypoint(new Waypoint(0,0, followRadius))
                .addWaypoint(new Waypoint(0, 10, followRadius))
                .build();

        waitForStart();

        if (isStopRequested()) return;

        pursuiter.setFollowPath(path);

        while (opModeIsActive() && !pursuiter.finishedFollowing()) {
            pursuiter.followPath();
            telemetry.addData("Robot Position", drive.getPositionTelemetry());
            telemetry.addData("Waypoint Index", pursuiter.waypointIndex);
            telemetry.update();
        }

        drive.drive(0, 0, 0);

    }
}
