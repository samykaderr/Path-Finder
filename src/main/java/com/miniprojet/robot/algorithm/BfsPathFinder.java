package com.miniprojet.robot.algorithm;

import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.Position;

import java.util.BitSet;
import java.util.List;

/**
 * Recherche en largeur (BFS) - Niveau 1, implementee sur index primitifs.
 *
 * <p>File FIFO circulaire ({@code int[]}) + {@code int[] parent} + {@link BitSet}
 * des visites : aucune allocation de {@link Position} ni de {@code HashMap}
 * pendant la recherche. Complexite O(V + E), optimal a cout uniforme.</p>
 */
public class BfsPathFinder implements PathFinder {

    @Override
    public PathResult find(Grid grid, long timeBudgetMillis) {
        long startNanos = System.nanoTime();
        Position start = grid.getStart();
        Position goal = grid.getGoal();

        if (!grid.isFree(start) || !grid.isFree(goal)) {
            return PathResult.notFound("BFS", new BitSet(), startNanos);
        }
        int startIndex = grid.index(start);
        int goalIndex = grid.index(goal);
        if (startIndex == goalIndex) {
            BitSet visited = new BitSet(grid.size());
            visited.set(startIndex);
            return PathResult.found("BFS", List.of(start), visited, startNanos);
        }

        int[] parent = grid.storage().newIntArray(-1);
        int[] queue = grid.storage().newIntArray(0);
        BitSet visited = grid.storage().newBitSet();
        int head = 0;
        int tail = 0;

        queue[tail++] = startIndex;
        visited.set(startIndex);

        int rows = grid.rows();
        int cols = grid.cols();
        int checks = 0;

        while (head < tail) {
            if ((++checks & 63) == 0 && IndexSearchSupport.overBudget(startNanos, timeBudgetMillis)) {
                return PathResult.timedOut("BFS", visited, startNanos);
            }
            int current = queue[head++];
            int row = current / cols;
            int col = current % cols;

            if (row > 0) {
                int n = current - cols;
                if (grid.isFree(n) && !visited.get(n)) {
                    visited.set(n);
                    parent[n] = current;
                    if (n == goalIndex) {
                        return PathResult.found("BFS", IndexSearchSupport.reconstruct(grid, parent, goalIndex),
                                visited, startNanos);
                    }
                    queue[tail++] = n;
                }
            }
            if (row + 1 < rows) {
                int n = current + cols;
                if (grid.isFree(n) && !visited.get(n)) {
                    visited.set(n);
                    parent[n] = current;
                    if (n == goalIndex) {
                        return PathResult.found("BFS", IndexSearchSupport.reconstruct(grid, parent, goalIndex),
                                visited, startNanos);
                    }
                    queue[tail++] = n;
                }
            }
            if (col > 0) {
                int n = current - 1;
                if (grid.isFree(n) && !visited.get(n)) {
                    visited.set(n);
                    parent[n] = current;
                    if (n == goalIndex) {
                        return PathResult.found("BFS", IndexSearchSupport.reconstruct(grid, parent, goalIndex),
                                visited, startNanos);
                    }
                    queue[tail++] = n;
                }
            }
            if (col + 1 < cols) {
                int n = current + 1;
                if (grid.isFree(n) && !visited.get(n)) {
                    visited.set(n);
                    parent[n] = current;
                    if (n == goalIndex) {
                        return PathResult.found("BFS", IndexSearchSupport.reconstruct(grid, parent, goalIndex),
                                visited, startNanos);
                    }
                    queue[tail++] = n;
                }
            }
        }
        return PathResult.notFound("BFS", visited, startNanos);
    }
}
