package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * New Bot + New Bot RPM Test: drive and shoot like the match TeleOp (turret auto-aim, rpm from the distance table),
 * with all of the RPM Test's volley logging. G1 X / B / Y still mark each ball IN / SHORT / LONG, L2 clears.
 * Files go to /sdcard/FIRST/rpm_tests/ and start with "match_".
 */
@TeleOp(name = "New Bot Match Test", group = "Test")
public class NewBotMatchTest extends NewBotRpmTest {
    @Override
    protected boolean matchMode() { return true; }
}
