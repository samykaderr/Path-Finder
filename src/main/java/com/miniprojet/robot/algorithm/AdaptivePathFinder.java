package com.miniprojet.robot.algorithm;

import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.Position;

/**
 * Strategie de <b>selection dynamique d'algorithme</b> (valorisee a l'evaluation).
 *
 * <p>A chaque lancement ou replanification, la decision est recalculee a partir
 * de l'etat courant de la grille (densite d'obstacles, distance depart->goal,
 * taille m) et de l'historique (replanifications, depassement de budget) :</p>
 * <ul>
 *   <li><b>BFS</b> par defaut : sur nos structures compactes (`int[]` FIFO), son
 *       cout par noeud est le plus faible (aucune file de priorite). Mesure plus
 *       rapide sur grille ouverte et labyrinthe a murs.</li>
 *   <li><b>Bi-A*</b> (personnalise) des que la densite d'obstacles est
 *       significative (>= 18 %) et que la distance est longue : les deux fronts
 *       se rejoignent au centre et divisent fortement le nombre de cases visitees,
 *       ce qui compense le cout de la file de priorite.</li>
 *   <li><b>A*</b> en regime turbulent dense (>= 3 replanifications) : un seul
 *       front a reconstruire a chaque blocage, tout en reduisant l'exploration
 *       par rapport a BFS.</li>
 *   <li><b>Bascule de securite</b> : en cas de depassement de budget avec une
 *       heuristique, la recherche suivante bascule immediatement vers BFS,
 *       dont le cout par noeud est minimal.</li>
 * </ul>
 *
 * <p>Le nom du resultat prefixe par {@code Auto:} rend la decision tracable en demo.</p>
 */
public final class AdaptivePathFinder implements PathFinder {

    private static final double DENSITY_THRESHOLD = 0.18;

    private final BfsPathFinder bfs = new BfsPathFinder();
    private final AStarPathFinder astar = new AStarPathFinder();
    private final BidirectionalAStarPathFinder biAstar = new BidirectionalAStarPathFinder();

    private int replanCount;
    private boolean lastTimedOut;
    private String lastChoice = "--";

    public synchronized void recordReplan() { replanCount++; }
    public synchronized String lastChoice() { return lastChoice; }
    public synchronized void resetHistory() {
        replanCount = 0;
        lastTimedOut = false;
        lastChoice = "--";
    }

    @Override
    public synchronized PathResult find(Grid grid, long timeBudgetMillis) {
        String chosen = choose(grid);
        PathResult result = run(chosen, grid, timeBudgetMillis);

        if (result.timedOut() && !"BFS".equals(chosen)) {
            PathResult fallback = bfs.find(grid, timeBudgetMillis);
            lastChoice = "Auto:" + chosen + "->BFS";
            lastTimedOut = fallback.timedOut();
            return relabel(fallback, lastChoice);
        }
        lastChoice = "Auto:" + chosen;
        lastTimedOut = result.timedOut();
        return relabel(result, lastChoice);
    }

    private String choose(Grid grid) {
        if (lastTimedOut) {
            return "BFS"; // repli immediat vers le cout par noeud le plus bas
        }
        int m = Math.max(grid.rows(), grid.cols());
        double density = (double) grid.obstacleCount() / grid.size();
        Position start = grid.getStart();
        Position goal = grid.getGoal();
        int distance = start.manhattanTo(goal);

        if (replanCount >= 3 && density >= DENSITY_THRESHOLD) {
            return "A*"; // regime turbulent dense : un seul front a reconstruire
        }
        if (density >= DENSITY_THRESHOLD && distance >= m / 3) {
            return "Bi-A*";
        }
        return "BFS"; // cout par noeud minimal sur grille peu obstruee
    }

    private PathResult run(String algorithm, Grid grid, long budgetMillis) {
        return switch (algorithm) {
            case "Bi-A*" -> biAstar.find(grid, budgetMillis);
            case "A*" -> astar.find(grid, budgetMillis);
            default -> bfs.find(grid, budgetMillis);
        };
    }

    private static PathResult relabel(PathResult r, String name) {
        return new PathResult(name, r.path(), r.visitedCount(), r.visitedBits(), r.timeNanos(), r.timedOut());
    }
}
