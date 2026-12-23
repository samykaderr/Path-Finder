package com.miniprojet.robot.algorithm;

import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.Position;

import java.util.BitSet;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * Resultat d'une recherche de chemin.
 * {@code path} est vide si aucun chemin n'existe ou si le budget temps a ete depasse.
 *
 * <p><b>Optimisation memoire :</b> les cases visitees sont conservees sous forme
 * d'un {@link BitSet} d'index (~ size/8 octets) au lieu d'un
 * {@code Set<Position>} qui allouerait un objet par case visitee. La conversion
 * en positions n'est faite qu'a la demande via {@link #visitedCells(Grid)}.</p>
 */
public record PathResult(
        String algorithmName,
        List<Position> path,
        int visitedCount,
        BitSet visitedBits,
        long timeNanos,
        boolean timedOut) {

    public static PathResult found(String algorithmName, List<Position> path, BitSet visitedBits, long startNanos) {
        return new PathResult(algorithmName, path, visitedBits.cardinality(), visitedBits,
                System.nanoTime() - startNanos, false);
    }

    public static PathResult notFound(String algorithmName, BitSet visitedBits, long startNanos) {
        return new PathResult(algorithmName, List.of(), visitedBits.cardinality(), visitedBits,
                System.nanoTime() - startNanos, false);
    }

    public static PathResult timedOut(String algorithmName, BitSet visitedBits, long startNanos) {
        return new PathResult(algorithmName, List.of(), visitedBits.cardinality(), visitedBits,
                System.nanoTime() - startNanos, true);
    }

    public static PathResult empty(String algorithmName, long startNanos) {
        return new PathResult(algorithmName, List.of(), 0, new BitSet(),
                System.nanoTime() - startNanos, false);
    }

    /** Conversion paresseuse pour les besoins d'affichage ou de test. */
    public Set<Position> visitedCells(Grid grid) {
        Set<Position> cells = new HashSet<>(Math.max(16, visitedCount * 2));
        visitedBits.stream().forEach(i -> cells.add(grid.positionOf(i)));
        return Set.copyOf(cells);
    }

    public long timeMillis() { return timeNanos / 1_000_000; }
    public double timeMillisExact() { return timeNanos / 1_000_000.0; }

    public boolean found() { return !path.isEmpty(); }

    /** Nombre de deplacements = cases du chemin - 1. */
    public int pathLength() { return path.isEmpty() ? 0 : path.size() - 1; }
}
