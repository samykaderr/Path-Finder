package com.miniprojet.robot.model;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * Grille du robot : obstacles fixes ou dynamiques, point de départ et destination.
 * Les déplacements sont autorisés en 4 directions (haut, bas, gauche, droite),
 * à coût uniforme — c'est ce qui rend BFS optimal et Manhattan admissible pour A*.
 */
public class Grid {

    private final int rows;
    private final int cols;
    private final Set<Position> obstacles = new HashSet<>();
    private Position start;
    private Position goal;

    public Grid(int rows, int cols, Position start, Position goal) {
        if (rows <= 0 || cols <= 0) {
            throw new IllegalArgumentException("Dimensions de grille invalides");
        }
        this.rows = rows;
        this.cols = cols;
        this.start = start;
        this.goal = goal;
    }

    public boolean inBounds(Position p) {
        return p.row() >= 0 && p.row() < rows && p.col() >= 0 && p.col() < cols;
    }

    /** Une case est praticable si elle est dans la grille et sans obstacle. */
    public boolean isFree(Position p) {
        return inBounds(p) && !obstacles.contains(p);
    }

    /** Voisins praticables d'une case (4-directions). */
    public List<Position> neighbors(Position p) {
        List<Position> result = new ArrayList<>(4);
        Position[] candidates = {
            new Position(p.row() - 1, p.col()),
            new Position(p.row() + 1, p.col()),
            new Position(p.row(), p.col() - 1),
            new Position(p.row(), p.col() + 1)
        };
        for (Position candidate : candidates) {
            if (isFree(candidate)) {
                result.add(candidate);
            }
        }
        return result;
    }

    public void addObstacle(Position p) {
        if (!p.equals(start) && !p.equals(goal)) {
            obstacles.add(p);
        }
    }

    public void removeObstacle(Position p) {
        obstacles.remove(p);
    }

    public boolean hasObstacle(Position p) {
        return obstacles.contains(p);
    }

    public void clearObstacles() {
        obstacles.clear();
    }

    public Set<Position> getObstacles() {
        return Set.copyOf(obstacles);
    }

    public int getRows() { return rows; }
    public int getCols() { return cols; }
    public Position getStart() { return start; }
    public Position getGoal() { return goal; }
    public void setStart(Position start) { this.start = start; }
    public void setGoal(Position goal) { this.goal = goal; }
}
