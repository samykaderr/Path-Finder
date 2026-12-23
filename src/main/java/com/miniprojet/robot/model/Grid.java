package com.miniprojet.robot.model;

import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.stream.IntStream;

/**
 * Grille du robot : obstacles fixes ou dynamiques, point de depart et destination.
 * Les deplacements sont autorises en 4 directions (haut, bas, gauche, droite),
 * a cout uniforme - c'est ce qui rend BFS optimal et Manhattan admissible pour A*.
 *
 * <p>Les obstacles sont stockes dans la structure compacte {@link CompactGridIndex}
 * (1 bit par case) ; les algorithmes manipulent des index {@code int} et des
 * tableaux primitifs, sans creer d'objet {@link Position} pendant la recherche.</p>
 */
public class Grid {

    private final CompactGridIndex storage;
    private Position start;
    private Position goal;

    public Grid(int rows, int cols, Position start, Position goal) {
        this.storage = new CompactGridIndex(rows, cols);
        setStart(start);
        setGoal(goal);
    }

    public CompactGridIndex storage() { return storage; }
    public int rows() { return storage.rows(); }
    public int cols() { return storage.cols(); }
    public int size() { return storage.size(); }
    public int getRows() { return rows(); }
    public int getCols() { return cols(); }
    public int index(int row, int col) { return storage.index(row, col); }
    public int index(Position p) { return storage.index(p); }
    public int rowOf(int index) { return storage.rowOf(index); }
    public int colOf(int index) { return storage.colOf(index); }
    public Position positionOf(int index) { return storage.positionOf(index); }

    public boolean inBounds(Position p) {
        return p != null && storage.inBounds(p.row(), p.col());
    }

    public boolean inBounds(int row, int col) { return storage.inBounds(row, col); }

    /** Une case est praticable si elle est dans la grille et sans obstacle. */
    public boolean isFree(Position p) {
        return inBounds(p) && !storage.hasObstacle(storage.index(p));
    }

    public boolean isFree(int index) {
        return index >= 0 && index < storage.size() && !storage.hasObstacle(index);
    }

    public boolean hasObstacle(int index) { return storage.hasObstacle(index); }

    /** Voisins praticables d'une case (4-directions). */
    public List<Position> neighbors(Position p) {
        int index = storage.index(p);
        int row = p.row();
        int col = p.col();
        int cols = storage.cols();
        List<Position> result = new java.util.ArrayList<>(4);
        if (row > 0 && isFree(index - cols)) result.add(new Position(row - 1, col));
        if (row + 1 < storage.rows() && isFree(index + cols)) result.add(new Position(row + 1, col));
        if (col > 0 && isFree(index - 1)) result.add(new Position(row, col - 1));
        if (col + 1 < cols && isFree(index + 1)) result.add(new Position(row, col + 1));
        return result;
    }

    public void addObstacle(Position p) {
        if (isFree(p) && !p.equals(start) && !p.equals(goal)) {
            storage.setObstacle(storage.index(p), true);
        }
    }

    public void removeObstacle(Position p) {
        if (inBounds(p)) {
            storage.setObstacle(storage.index(p), false);
        }
    }

    public boolean hasObstacle(Position p) {
        return inBounds(p) && storage.hasObstacle(storage.index(p));
    }

    public void clearObstacles() { storage.clearObstacles(); }
    public int obstacleCount() { return storage.obstacleCount(); }
    public IntStream obstacleIndices() { return storage.obstacleIndices(); }

    /** Vue immuable pour les API grand public ; preferer {@link #obstacleIndices()} en boucle. */
    public Set<Position> getObstacles() {
        Set<Position> result = new HashSet<>(Math.max(16, obstacleCount() * 2));
        obstacleIndices().forEach(i -> result.add(positionOf(i)));
        return Set.copyOf(result);
    }

    public Position getStart() { return start; }
    public Position getGoal() { return goal; }

    /** Deplace le depart et libere la case si elle etait obstacle. */
    public void setStart(Position start) {
        if (!inBounds(start)) {
            throw new IllegalArgumentException("Depart hors de la grille");
        }
        this.start = start;
        if (storage.hasObstacle(storage.index(start))) {
            storage.setObstacle(storage.index(start), false);
        }
    }

    /** Deplace la destination et libere la case si elle etait obstacle. */
    public void setGoal(Position goal) {
        if (!inBounds(goal)) {
            throw new IllegalArgumentException("Destination hors de la grille");
        }
        this.goal = goal;
        if (storage.hasObstacle(storage.index(goal))) {
            storage.setObstacle(storage.index(goal), false);
        }
    }
}
