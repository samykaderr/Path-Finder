package com.miniprojet.robot.view;

import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.Position;
import javafx.scene.canvas.Canvas;
import javafx.scene.canvas.GraphicsContext;
import javafx.scene.paint.Color;

/**
 * Affichage de la grille : obstacles, départ, destination, robot
 * et chemin dessiné sous forme de ligne continue.
 */
public class GridView extends Canvas {

    private final Grid grid;
    private java.util.List<Position> path = java.util.List.of();
    private Position robotPosition;

    public GridView(Grid grid) {
        this.grid = grid;
        this.robotPosition = grid.getStart();
        setWidth(grid.getCols() * cellSize());
        setHeight(grid.getRows() * cellSize());
        draw();
    }

    public int cellSize() {
        return 32;
    }

    public void setPath(java.util.List<Position> path) {
        this.path = path == null ? java.util.List.of() : path;
        draw();
    }

    public void setRobotPosition(Position robotPosition) {
        this.robotPosition = robotPosition;
        draw();
    }

    public Position getRobotPosition() {
        return robotPosition;
    }

    /** Convertit un clic (coordonnées canvas) en case de la grille. */
    public Position cellAt(double x, double y) {
        int col = (int) (x / cellSize());
        int row = (int) (y / cellSize());
        Position p = new Position(row, col);
        return grid.inBounds(p) ? p : null;
    }

    public void draw() {
        GraphicsContext gc = getGraphicsContext2D();
        int cs = cellSize();
        gc.setFill(Color.WHITE);
        gc.fillRect(0, 0, getWidth(), getHeight());

        // Grille
        gc.setStroke(Color.LIGHTGRAY);
        for (int r = 0; r <= grid.getRows(); r++) {
            gc.strokeLine(0, r * cs, getWidth(), r * cs);
        }
        for (int c = 0; c <= grid.getCols(); c++) {
            gc.strokeLine(c * cs, 0, c * cs, getHeight());
        }

        // Obstacles
        gc.setFill(Color.DARKGRAY);
        for (Position obstacle : grid.getObstacles()) {
            gc.fillRect(obstacle.col() * cs + 1, obstacle.row() * cs + 1, cs - 2, cs - 2);
        }

        // Chemin : ligne joignant les centres des cases
        if (path != null && path.size() > 1) {
            gc.setStroke(Color.DODGERBLUE);
            gc.setLineWidth(4);
            gc.beginPath();
            for (int i = 0; i < path.size(); i++) {
                double x = path.get(i).col() * cs + cs / 2.0;
                double y = path.get(i).row() * cs + cs / 2.0;
                if (i == 0) {
                    gc.moveTo(x, y);
                } else {
                    gc.lineTo(x, y);
                }
            }
            gc.stroke();
            gc.setLineWidth(1);
        }

        drawMarker(gc, grid.getStart(), Color.GREEN, "S");
        drawMarker(gc, grid.getGoal(), Color.RED, "G");
        if (robotPosition != null) {
            drawMarker(gc, robotPosition, Color.ORANGE, "R");
        }
    }

    private void drawMarker(GraphicsContext gc, Position p, Color color, String label) {
        if (p == null) {
            return;
        }
        int cs = cellSize();
        double x = p.col() * cs;
        double y = p.row() * cs;
        gc.setFill(color);
        gc.fillOval(x + 3, y + 3, cs - 6, cs - 6);
        gc.setFill(Color.WHITE);
        gc.fillText(label, x + cs / 2.0 - 3, y + cs / 2.0 + 4);
    }
}
