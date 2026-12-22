package com.miniprojet.robot.algorithm;

import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.Position;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.Comparator;
import java.util.List;
import java.util.PriorityQueue;

/**
 * Algorithme personnalisé : <b>A* bidirectionnel sur index primitifs</b> (Bi-A*).
 *
 * <p>Deux recherches A* progresses simultanément depuis le départ et depuis la
 * destination, avec les heuristiques de Manhattan symétriques
 * {@code hF(u) = d(u, goal)} et {@code hB(u) = d(u, start)}, toutes deux
 * admissibles et cohérentes sur une grille 4-directions à coût uniforme.</p>
 *
 * <p><b>Optimalité :</b> avec les coûts réduits {@code fF(u)=gF(u)+h(u,goal)} et
 * {@code fB(u)=gB(u)+h(u,start)}, l'arrêt a lieu dès que
 * {@code min(fF) + min(fB) >= bestCost + h(start,goal)}, où {@code bestCost} est
 * le meilleur coût de rencontre trouvé. Aucune arête non encore explorée ne peut
 * alors produire un chemin plus court : le chemin retourné est optimal. En
 * pratique les deux fronts se rejoignent au milieu, ce qui réduit le nombre de
 * cases visitées par rapport à A* unidirectionnel sur les grandes grilles.</p>
 *
 * <p><b>Mémoire :</b> 4 tableaux {@code int[]} + 2 {@link BitSet} (taille V),
 * contre des {@code HashMap} boxées pour l'A* classique ; aucune allocation de
 * {@link Position} pendant la recherche.</p>
 */
public class BidirectionalAStarPathFinder implements PathFinder {

    private record Node(int index, int f) {}

    @Override
    public PathResult find(Grid grid, long timeBudgetMillis) {
        long startNanos = System.nanoTime();
        Position start = grid.getStart();
        Position goal = grid.getGoal();

        if (!grid.isFree(start) || !grid.isFree(goal)) {
            return PathResult.notFound("Bi-A*", new BitSet(), startNanos);
        }
        int startIndex = grid.index(start);
        int goalIndex = grid.index(goal);
        if (startIndex == goalIndex) {
            BitSet visited = new BitSet(grid.size());
            visited.set(startIndex);
            return PathResult.found("Bi-A*", List.of(start), visited, startNanos);
        }

        int size = grid.size();
        int rows = grid.rows();
        int cols = grid.cols();

        int[] gF = grid.storage().newIntArray(Integer.MAX_VALUE);
        int[] parentF = grid.storage().newIntArray(-1);
        BitSet closedF = grid.storage().newBitSet();
        PriorityQueue<Node> openF = new PriorityQueue<>(Comparator.comparingInt(Node::f));

        int[] gB = grid.storage().newIntArray(Integer.MAX_VALUE);
        int[] parentB = grid.storage().newIntArray(-1);
        BitSet closedB = grid.storage().newBitSet();
        PriorityQueue<Node> openB = new PriorityQueue<>(Comparator.comparingInt(Node::f));

        gF[startIndex] = 0;
        gB[goalIndex] = 0;
        openF.add(new Node(startIndex, IndexSearchSupport.manhattan(grid, startIndex, goalIndex)));
        openB.add(new Node(goalIndex, IndexSearchSupport.manhattan(grid, goalIndex, startIndex)));

        int[] best = {Integer.MAX_VALUE, -1}; // [coût, index de rencontre]
        int manhattanST = IndexSearchSupport.manhattan(grid, startIndex, goalIndex);
        boolean timedOut = false;

        while (!openF.isEmpty() && !openB.isEmpty()) {
            if (IndexSearchSupport.overBudget(startNanos, timeBudgetMillis)) {
                timedOut = true;
                break;
            }
            // Critère d'arrêt exact (coûts réduits) : min(fF) + min(fB) >= bestCost + h(start,goal).
            // Sans le terme h(start,goal), l'arrêt serait prématuré dès qu'un détour existe.
            int minF = peekValidF(openF, closedF, gF, grid, goalIndex);
            int minB = peekValidF(openB, closedB, gB, grid, startIndex);
            if (minF == Integer.MAX_VALUE || minB == Integer.MAX_VALUE
                    || (best[0] != Integer.MAX_VALUE && minF + minB >= best[0] + manhattanST)) {
                break;
            }

            // Étape avant (depuis start), avec détection de rencontre.
            int currentF = popValid(openF, closedF, gF, grid, goalIndex);
            if (currentF != -1) {
                closedF.set(currentF);
                if (closedB.get(currentF) && gF[currentF] + gB[currentF] < best[0]) {
                    best[0] = gF[currentF] + gB[currentF];
                    best[1] = currentF;
                }
                int tentativeG = gF[currentF] + 1;
                int row = currentF / cols;
                int col = currentF % cols;
                if (row > 0) relaxF(currentF - cols, currentF, tentativeG, goalIndex, gF, parentF, closedF, closedB, gB, openF, grid, best);
                if (row + 1 < rows) relaxF(currentF + cols, currentF, tentativeG, goalIndex, gF, parentF, closedF, closedB, gB, openF, grid, best);
                if (col > 0) relaxF(currentF - 1, currentF, tentativeG, goalIndex, gF, parentF, closedF, closedB, gB, openF, grid, best);
                if (col + 1 < cols) relaxF(currentF + 1, currentF, tentativeG, goalIndex, gF, parentF, closedF, closedB, gB, openF, grid, best);
            }

            // Étape arrière (depuis goal), avec détection de rencontre.
            int currentB = popValid(openB, closedB, gB, grid, startIndex);
            if (currentB != -1) {
                closedB.set(currentB);
                if (closedF.get(currentB) && gB[currentB] + gF[currentB] < best[0]) {
                    best[0] = gB[currentB] + gF[currentB];
                    best[1] = currentB;
                }
                int tentativeG = gB[currentB] + 1;
                int row = currentB / cols;
                int col = currentB % cols;
                if (row > 0) relaxB(currentB - cols, currentB, tentativeG, startIndex, gB, parentB, closedB, closedF, gF, openB, grid, best);
                if (row + 1 < rows) relaxB(currentB + cols, currentB, tentativeG, startIndex, gB, parentB, closedB, closedF, gF, openB, grid, best);
                if (col > 0) relaxB(currentB - 1, currentB, tentativeG, startIndex, gB, parentB, closedB, closedF, gF, openB, grid, best);
                if (col + 1 < cols) relaxB(currentB + 1, currentB, tentativeG, startIndex, gB, parentB, closedB, closedF, gF, openB, grid, best);
            }
        }

        BitSet visited = new BitSet(size);
        visited.or(closedF);
        visited.or(closedB);
        BitSet visitedCells = visited;

        if (timedOut) {
            return PathResult.timedOut("Bi-A*", visitedCells, startNanos);
        }
        int meet = best[1];
        if (meet == -1) {
            return PathResult.notFound("Bi-A*", visitedCells, startNanos);
        }
        return PathResult.found("Bi-A*", reconstructBidirectional(grid, parentF, parentB, meet, goalIndex),
                visitedCells, startNanos);
    }

    private static void relaxF(int neighbor, int current, int tentativeG, int goalIndex,
                               int[] gF, int[] parentF, BitSet closedF, BitSet closedB, int[] gB,
                               PriorityQueue<Node> openF, Grid grid, int[] best) {
        if (closedF.get(neighbor) || !grid.isFree(neighbor) || tentativeG >= gF[neighbor]) {
            return;
        }
        gF[neighbor] = tentativeG;
        parentF[neighbor] = current;
        if (closedB.get(neighbor) && tentativeG + gB[neighbor] < best[0]) {
            best[0] = tentativeG + gB[neighbor];
            best[1] = neighbor;
        }
        openF.add(new Node(neighbor, tentativeG + IndexSearchSupport.manhattan(grid, neighbor, goalIndex)));
    }

    private static void relaxB(int neighbor, int current, int tentativeG, int startIndex,
                               int[] gB, int[] parentB, BitSet closedB, BitSet closedF, int[] gF,
                               PriorityQueue<Node> openB, Grid grid, int[] best) {
        if (closedB.get(neighbor) || !grid.isFree(neighbor) || tentativeG >= gB[neighbor]) {
            return;
        }
        gB[neighbor] = tentativeG;
        parentB[neighbor] = current;
        if (closedF.get(neighbor) && tentativeG + gF[neighbor] < best[0]) {
            best[0] = tentativeG + gF[neighbor];
            best[1] = neighbor;
        }
        openB.add(new Node(neighbor, tentativeG + IndexSearchSupport.manhattan(grid, neighbor, startIndex)));
    }

    private static boolean isValid(Node node, BitSet closed, int[] g, Grid grid, int target) {
        return !closed.get(node.index) && node.f == g[node.index] + IndexSearchSupport.manhattan(grid, node.index, target);
    }

    private static int peekValidF(PriorityQueue<Node> open, BitSet closed, int[] g, Grid grid, int target) {
        while (!open.isEmpty() && !isValid(open.peek(), closed, g, grid, target)) {
            open.poll();
        }
        return open.isEmpty() ? Integer.MAX_VALUE : open.peek().f;
    }

    private static int popValid(PriorityQueue<Node> open, BitSet closed, int[] g, Grid grid, int target) {
        while (!open.isEmpty()) {
            Node node = open.poll();
            if (isValid(node, closed, g, grid, target)) {
                return node.index;
            }
        }
        return -1;
    }

    private static List<Position> reconstructBidirectional(Grid grid, int[] parentF, int[] parentB,
                                                            int meet, int goalIndex) {
        List<Position> path = new ArrayList<>();
        for (int i = meet; i != -1; i = parentF[i]) {
            path.add(grid.positionOf(i));
        }
        java.util.Collections.reverse(path); // start ... meet
        int cur = parentB[meet];
        while (cur != -1) {
            path.add(grid.positionOf(cur));
            if (cur == goalIndex) {
                break;
            }
            cur = parentB[cur];
        }
        return path;
    }
}
