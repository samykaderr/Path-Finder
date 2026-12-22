package com.miniprojet.robot.algorithm;

import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.Position;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** Utilitaires partagés par les recherches indexées sur tableaux primitifs. */
final class IndexSearchSupport {

    private IndexSearchSupport() {}

    /** Reconstitue le chemin depuis le début jusqu'à {@code goalIndex}. */
    static List<Position> reconstruct(Grid grid, int[] parent, int goalIndex) {
        List<Position> path = new ArrayList<>();
        int current = goalIndex;
        while (current != -1) {
            path.add(grid.positionOf(current));
            current = parent[current];
        }
        Collections.reverse(path);
        return path;
    }

    /** Heuristique de Manhattan calculée directement sur les index, sans objet. */
    static int manhattan(Grid grid, int a, int b) {
        return Math.abs(grid.rowOf(a) - grid.rowOf(b)) + Math.abs(grid.colOf(a) - grid.colOf(b));
    }

    /** Temps écoulé en nanosecondes depuis {@code startNanos}. */
    static long elapsedNanos(long startNanos) {
        return System.nanoTime() - startNanos;
    }

    static boolean overBudget(long startNanos, long budgetMillis) {
        return elapsedNanos(startNanos) > budgetMillis * 1_000_000L;
    }
}
