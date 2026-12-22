package com.miniprojet.robot.algorithm;

import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.Position;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Queue;
import java.util.Set;

/**
 * Recherche en largeur (BFS) — Niveau 1.
 * File FIFO : les cases sont explorées par distance croissante depuis le départ,
 * donc le premier chemin trouvé est le plus court (coûts uniformes).
 * Complexité : O(V + E), V = nombre de cases, E = arêtes.
 */
public class BfsPathFinder implements PathFinder {

    @Override
    public PathResult find(Grid grid) {
        long startNanos = System.nanoTime();
        Position start = grid.getStart();
        Position goal = grid.getGoal();

        Queue<Position> queue = new ArrayDeque<>();
        Set<Position> visited = new HashSet<>();
        Map<Position, Position> parent = new HashMap<>();

        queue.add(start);
        visited.add(start);

        while (!queue.isEmpty()) {
            Position current = queue.poll();
            if (current.equals(goal)) {
                List<Position> path = reconstruct(parent, goal);
                long elapsed = (System.nanoTime() - startNanos) / 1_000_000;
                return new PathResult("BFS", path, visited.size(), elapsed);
            }
            for (Position neighbor : grid.neighbors(current)) {
                if (visited.add(neighbor)) {
                    parent.put(neighbor, current);
                    queue.add(neighbor);
                }
            }
        }
        return PathResult.notFound("BFS", visited.size(), startNanos);
    }

    static List<Position> reconstruct(Map<Position, Position> parent, Position goal) {
        List<Position> path = new ArrayList<>();
        Position current = goal;
        while (current != null) {
            path.add(current);
            current = parent.get(current);
        }
        Collections.reverse(path);
        return path;
    }
}
