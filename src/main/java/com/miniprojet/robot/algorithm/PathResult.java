package com.miniprojet.robot.algorithm;

import com.miniprojet.robot.model.Position;

import java.util.List;

/**
 * Résultat d'une recherche de chemin.
 * {@code path} est vide si aucun chemin n'existe.
 * {@code visitedCount} et {@code timeMillis} servent à la comparaison BFS vs A* (rapport, Niveau 3).
 */
public record PathResult(
        String algorithmName,
        List<Position> path,
        int visitedCount,
        long timeMillis) {

    public static PathResult notFound(String algorithmName, int visitedCount, long startNanos) {
        long elapsed = (System.nanoTime() - startNanos) / 1_000_000;
        return new PathResult(algorithmName, List.of(), visitedCount, elapsed);
    }

    public boolean found() {
        return !path.isEmpty();
    }

    /** Nombre de déplacements = cases du chemin - 1. */
    public int pathLength() {
        return path.isEmpty() ? 0 : path.size() - 1;
    }
}
