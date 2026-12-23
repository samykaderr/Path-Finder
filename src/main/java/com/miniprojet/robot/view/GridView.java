package com.miniprojet.robot.view;

import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.Position;
import javafx.scene.canvas.Canvas;
import javafx.scene.canvas.GraphicsContext;
import javafx.scene.paint.Color;
import javafx.scene.text.Font;

import java.util.BitSet;
import java.util.List;

/**
 * Affichage de la grille : obstacles, depart, destination, robot, cases visitees
 * et chemin dessine sous forme de ligne continue.
 *
 * <p>La taille de cellule est calculee pour que toute grille (60x60, 80x80,
 * 100x100, ...) tienne dans la zone d'affichage, et les obstacles sont parcourus
 * via {@link Grid#obstacleIndices()} sans construire de {@code Set} a chaque frame.</p>
 */
public class GridView extends Canvas {

    private final Grid grid;
    private double cellSize;
    private List<Position> path = List.of();
    private Position robotPosition;
    private BitSet visitedBits = new BitSet();

    public GridView(Grid grid) {
        this(grid, 620);
    }

    public GridView(Grid grid, double displayPixels) {
        this.grid = grid;
        this.robotPosition = grid.getStart();
        this.cellSize = Math.max(3.0, displayPixels / Math.max(grid.rows(), grid.cols()));
        setWidth(grid.cols() * cellSize);
        setHeight(grid.rows() * cellSize);
        draw();
    }

    public double cellSize() { return cellSize; }

    /** Redimensionne la grille pour utiliser l'espace disponible sans deformer les cellules. */
    public void resizeTo(double availableWidth, double availableHeight) {
        if (availableWidth <= 0 || availableHeight <= 0) {
            return;
        }
        cellSize = Math.max(1.0, Math.min(availableWidth / grid.cols(), availableHeight / grid.rows()));
        setWidth(grid.cols() * cellSize);
        setHeight(grid.rows() * cellSize);
        draw();
    }

    public void setPath(List<Position> path) {
        this.path = path == null ? List.of() : path;
        draw();
    }

    /** Cases visitees sous forme de bits d'index (aucune conversion en objets). */
    public void setVisitedBits(BitSet visitedBits) {
        this.visitedBits = visitedBits == null ? new BitSet() : visitedBits;
        draw();
    }

    public void setRobotPosition(Position robotPosition) {
        this.robotPosition = robotPosition;
        draw();
    }

    public Position getRobotPosition() { return robotPosition; }

    /** Convertit un clic (coordonnees canvas) en case de la grille. */
    public Position cellAt(double x, double y) {
        int col = (int) (x / cellSize);
        int row = (int) (y / cellSize);
        Position p = new Position(row, col);
        return grid.inBounds(p) ? p : null;
    }

    public void draw() {
        GraphicsContext gc = getGraphicsContext2D();
        double cs = cellSize;
        gc.setFill(Color.web("#F8FAFC"));
        gc.fillRect(0, 0, getWidth(), getHeight());

        // Grille
        gc.setStroke(Color.web("#CBD5E1"));
        gc.setLineWidth(0.5);
        for (int r = 0; r <= grid.rows(); r++) {
            gc.strokeLine(0, r * cs, getWidth(), r * cs);
        }
        for (int c = 0; c <= grid.cols(); c++) {
            gc.strokeLine(c * cs, 0, c * cs, getHeight());
        }

        // Cases explorees (option visuelle pour la demo N3) : parcours direct des bits
        gc.setFill(Color.rgb(251, 191, 36, 0.62));
        visitedBits.stream().forEach(i -> {
            if (!grid.hasObstacle(i)) {
                gc.fillRect(grid.colOf(i) * cs + 0.5, grid.rowOf(i) * cs + 0.5, cs - 1, cs - 1);
            }
        });

        // Obstacles : parcours direct des bits, sans allocation
        gc.setFill(Color.web("#1E293B"));
        grid.obstacleIndices().forEach(i ->
                gc.fillRect(grid.colOf(i) * cs + 0.5, grid.rowOf(i) * cs + 0.5, cs - 1, cs - 1));

        // Chemin : ligne joignant les centres des cases
        if (path.size() > 1) {
            gc.setStroke(Color.web("#0EA5E9"));
            gc.setLineWidth(Math.max(1.5, cs * 0.3));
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

        drawMarker(gc, grid.getStart(), Color.web("#16A34A"), "S");
        drawMarker(gc, grid.getGoal(), Color.web("#DC2626"), "G");
        if (robotPosition != null) {
            drawMarker(gc, robotPosition, Color.web("#F97316"), "R");
        }
    }

    private void drawMarker(GraphicsContext gc, Position p, Color color, String label) {
        if (p == null) {
            return;
        }
        double cs = cellSize;
        double x = p.col() * cs;
        double y = p.row() * cs;
        gc.setFill(color);
        gc.fillOval(x + 1, y + 1, cs - 2, cs - 2);
        gc.setFont(Font.font(Math.max(7.0, cs * 0.65)));
        gc.setFill(Color.WHITE);
        gc.fillText(label, x + cs * 0.3, y + cs * 0.72);
    }
}
