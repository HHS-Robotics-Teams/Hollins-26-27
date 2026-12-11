package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import org.firstinspires.ftc.teamcode.field.FieldPositions;

public final class Drawing {
    private Drawing() {}

    /** Draws the BioBuzz (2026-27) field layout, grid, Hive, Flowers, and Loading Zones directly onto the Dashboard canvas. */
    public static void drawField(Canvas c) {
        // Field Outer Perimeter (144" x 144")
        c.setStrokeWidth(2);
        c.setStroke("#757575");
        c.strokeRect(-72, -72, 144, 144);

        // Tile Grid Lines
        c.setStrokeWidth(1);
        c.setStroke("#333333");
        for (int i = -48; i <= 48; i += 24) {
            c.strokeLine(i, -72, i, 72);
            c.strokeLine(-72, i, 72, i);
        }

        // Center Alliance Line (y = 0)
        c.setStrokeWidth(2);
        c.setStroke("#888888");
        c.strokeLine(-72, 0, 72, 0);

        // --- HIVE (Center Structure) ---
        c.setStrokeWidth(2);
        c.setStroke("#FFC107"); // Yellow Hive Center
        c.strokeRect(-18, -18, 36, 36);

        // Cells
        c.setStroke("#E91E63"); // Red Cells
        c.strokeCircle(FieldPositions.CELL_START_UP.x, FieldPositions.CELL_START_UP.y, 6);
        c.strokeCircle(FieldPositions.CELL_START_DOWN.x, FieldPositions.CELL_START_DOWN.y, 6);

        // --- FLOWERS ---
        c.setStroke("#4CAF50"); // Green Flowers
        c.strokeCircle(FieldPositions.FLOWER_RED_WALL.x, FieldPositions.FLOWER_RED_WALL.y, 4);
        c.strokeCircle(FieldPositions.FLOWER_BLUE_WALL.x, FieldPositions.FLOWER_BLUE_WALL.y, 4);
        c.strokeCircle(FieldPositions.FLOWER_AUDIENCE_WALL.x, FieldPositions.FLOWER_AUDIENCE_WALL.y, 4);
        c.strokeCircle(FieldPositions.FLOWER_FAR_WALL.x, FieldPositions.FLOWER_FAR_WALL.y, 4);

        // --- ZONES ---
        // Red Loading Zone (-48..-24, -72..-61)
        c.setStroke("#F44336"); // Red
        c.strokeRect(-48, -72, 24, 11);

        // Blue Loading Zone (24..48, 61..72)
        c.setStroke("#2196F3"); // Blue
        c.strokeRect(24, 61, 24, 11);

        // Red Garden (70..72, -72..-49)
        c.setStroke("#FF5722");
        c.strokeRect(70, -72, 2, 23);

        // Blue Garden (-72..-70, 49..72)
        c.setStroke("#03A9F4");
        c.strokeRect(-72, 49, 2, 23);
    }

    public static void drawRobot(Canvas c, Pose2d t) {
        final double ROBOT_RADIUS = 9;

        c.setStrokeWidth(1);
        c.strokeCircle(t.position.x, t.position.y, ROBOT_RADIUS);

        Vector2d halfv = t.heading.vec().times(0.5 * ROBOT_RADIUS);
        Vector2d p1 = t.position.plus(halfv);
        Vector2d p2 = p1.plus(halfv);
        c.strokeLine(p1.x, p1.y, p2.x, p2.y);
    }
}
