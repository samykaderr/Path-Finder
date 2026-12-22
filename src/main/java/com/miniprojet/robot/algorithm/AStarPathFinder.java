package com.miniprojet.robot.algorithm;

import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.Position;

import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.PriorityQueue;
import java.util.Set;

/**
 * A* — Niveau 3 : plus court chemin sous contrainte de temps.
 *
 * f(p) = g(p) + h(p)
 *   g(p) = coût exact depuis le départ,
 *   h(p) = distance de Manhattan jusqu'à la destination.
 *
 * L'heuristique de Manhattan est <b>admissible</b> sur une grille en 4-directions
 * à coût uniforme (elle ne surestime jamais le vrai coût restant), donc A* reste
 * optimal tout en explorant (en général) beaucoup moins de cases que BFS.
 */
public class AStarPathFinder implements PathFinder {

    private record Node(Position position, int f) {
    }

    @Override
    public PathResult find(Grid grid) {
        long startNanos = System.nanoTime();
        Position start = grid.getStart();
        Position goal = grid.getGoal();

        Map<Position, Integer> gScore = new HashMap<>();
        Map<Position, Position> parent = new HashMap<>();
        Set<Position> visited = new HashSet<>();

        PriorityQueue<Node> open = new PriorityQueue<>(Comparator.comparingInt(Node::f));
        gScore.put(start, 0);
        open.add(new Node(start, start.manhattanTo(goal)));

        while (!open.isEmpty()) {
            Position current = open.poll().position();
            if (!visited.add(current)) {
                continue;
            }
            if (current.equals(goal)) {
                List<Position> path = BfsPathFinder.reconstruct(parent, goal);
                long elapsed = (System.nanoTime() - startNanos) / 1_000_000;
                return new PathResult("A*", path, visited.size(), elapsed);
            }
            int tentativeG = gScore.get(current) + 1;
            for (Position neighbor : grid.neighbors(current)) {
                if (tentativeG < gScore.getOrDefault(neighbor, Integer.MAX_VALUE)) {
                    gScore.put(neighbor, tentativeG);
                    parent.put(neighbor, current);
                    int f = tentativeG + neighbor.manhattanTo(goal);
                    open.add(new Node(neighbor, f));
                }
            }
        }
        return PathResult.notFound("A*", visited.size(), startNanos);
    }
}
