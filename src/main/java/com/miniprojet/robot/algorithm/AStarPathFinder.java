package com.miniprojet.robot.algorithm;

import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.Position;

import java.util.BitSet;
import java.util.Comparator;
import java.util.List;
import java.util.PriorityQueue;

/**
 * A* - Niveau 3 : plus court chemin sous contrainte de temps.
 *
 * <p>f(p) = g(p) + h(p), avec h = distance de Manhattan (admissible et coherente
 * sur une grille 4-directions a cout uniforme -> optimalite garantie). Implemente
 * sur {@code int[] gScore}, {@code int[] parent}, {@link BitSet closed} et une
 * file de priorite de noeuds primitifs : zero {@code HashMap} et zero
 * {@code Position} alloues pendant la recherche.</p>
 */
public class AStarPathFinder implements PathFinder {

    private record Node(int index, int f) {}

    @Override
    public PathResult find(Grid grid, long timeBudgetMillis) {
        long startNanos = System.nanoTime();
        Position start = grid.getStart();
        Position goal = grid.getGoal();

        if (!grid.isFree(start) || !grid.isFree(goal)) {
            return PathResult.notFound("A*", new BitSet(), startNanos);
        }
        int startIndex = grid.index(start);
        int goalIndex = grid.index(goal);
        if (startIndex == goalIndex) {
            BitSet visited = new BitSet(grid.size());
            visited.set(startIndex);
            return PathResult.found("A*", List.of(start), visited, startNanos);
        }

        int[] gScore = grid.storage().newIntArray(Integer.MAX_VALUE);
        int[] parent = grid.storage().newIntArray(-1);
        BitSet closed = grid.storage().newBitSet();
        PriorityQueue<Node> open = new PriorityQueue<>(Comparator.comparingInt(Node::f));

        gScore[startIndex] = 0;
        open.add(new Node(startIndex, IndexSearchSupport.manhattan(grid, startIndex, goalIndex)));

        int rows = grid.rows();
        int cols = grid.cols();

        while (!open.isEmpty()) {
            if (IndexSearchSupport.overBudget(startNanos, timeBudgetMillis)) {
                return PathResult.timedOut("A*", closed, startNanos);
            }
            int current = open.poll().index;
            if (closed.get(current)) {
                continue; // entree obsolete
            }
            closed.set(current);
            if (current == goalIndex) {
                return PathResult.found("A*", IndexSearchSupport.reconstruct(grid, parent, goalIndex),
                        closed, startNanos);
            }
            int tentativeG = gScore[current] + 1;
            int row = current / cols;
            int col = current % cols;

            if (row > 0) relax(current, current - cols, tentativeG, goalIndex, gScore, parent, closed, open, grid);
            if (row + 1 < rows) relax(current, current + cols, tentativeG, goalIndex, gScore, parent, closed, open, grid);
            if (col > 0) relax(current, current - 1, tentativeG, goalIndex, gScore, parent, closed, open, grid);
            if (col + 1 < cols) relax(current, current + 1, tentativeG, goalIndex, gScore, parent, closed, open, grid);
        }
        return PathResult.notFound("A*", closed, startNanos);
    }

    private static void relax(int current, int neighbor, int tentativeG, int goalIndex,
                              int[] gScore, int[] parent, BitSet closed,
                              PriorityQueue<Node> open, Grid grid) {
        if (closed.get(neighbor) || !grid.isFree(neighbor) || tentativeG >= gScore[neighbor]) {
            return;
        }
        gScore[neighbor] = tentativeG;
        parent[neighbor] = current;
        open.add(new Node(neighbor, tentativeG + IndexSearchSupport.manhattan(grid, neighbor, goalIndex)));
    }
}
