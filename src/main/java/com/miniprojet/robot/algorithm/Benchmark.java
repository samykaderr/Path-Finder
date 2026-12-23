package com.miniprojet.robot.algorithm;

import com.miniprojet.robot.model.CompactGridIndex;
import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.GridFactory;

import java.util.ArrayList;
import java.util.List;

/**
 * Benchmark officiel du projet : temps moyen de calcul par algorithme et par
 * scenario, compare a la limite imposee par l'enonce ({@code m} ms pour m x m).
 *
 * <p>Execution : {@code java -cp target/classes com.miniprojet.robot.algorithm.Benchmark}
 * ou via le bouton "Benchmark" de l'interface.</p>
 */
public final class Benchmark {

    public static final int WARMUP_RUNS = 3;
    public static final int MEASURED_RUNS = 20;

    public record Row(String scenario, int m, String algorithm, boolean found,
                      int pathLength, int visited, double meanMillis, long budgetMillis, boolean withinBudget) {}

    private Benchmark() {}

    public static List<Row> run() {
        List<Scenario> scenarios = List.of(
                new Scenario("60x60 ouverte", GridFactory.open(60)),
                new Scenario("60x60 demo (murs)", GridFactory.demo(60)),
                new Scenario("60x60 mur+ouverture", GridFactory.wallWithGap(60)),
                new Scenario("60x60 dense 25%", GridFactory.dense(60, 0.25)),
                new Scenario("80x80 demo", GridFactory.demo(80)),
                new Scenario("100x100 ouverte", GridFactory.open(100))
        );

        List<Row> rows = new ArrayList<>();
        for (Scenario scenario : scenarios) {
            long budget = PathFinder.defaultBudgetMillis(scenario.grid);
            for (PathFinder finder : freshFinders()) {
                for (int i = 0; i < WARMUP_RUNS; i++) {
                    finder.find(scenario.grid, budget);
                }
                long totalNanos = 0;
                PathResult last = null;
                for (int i = 0; i < MEASURED_RUNS; i++) {
                    last = finder.find(scenario.grid, budget);
                    totalNanos += last.timeNanos();
                }
                double meanMillis = totalNanos / (MEASURED_RUNS * 1_000_000.0);
                assert last != null;
                rows.add(new Row(scenario.name, scenario.m(), finder.getClass().getSimpleName(),
                        last.found(), last.pathLength(), last.visitedCount(), meanMillis, budget,
                        meanMillis <= budget && !last.timedOut()));
            }
        }
        return rows;
    }

    /** Nouvelle liste de strategies (l'adaptatif est sans historique pour chaque scenario). */
    private static List<PathFinder> freshFinders() {
        return List.of(
                new BfsPathFinder(),
                new AStarPathFinder(),
                new BidirectionalAStarPathFinder(),
                new AdaptivePathFinder()
        );
    }

    /** Comparaison chiffree memoire : BitSet personnalise vs HashSet&lt;Position&gt;. */
    public static String memoryReport() {
        Grid g = GridFactory.dense(60, 0.25);
        int obstacles = g.obstacleCount();
        long bitsetBytes = g.storage().obstacleBitsBytes();
        long hashSetBytes = CompactGridIndex.estimatedHashSetBytes(obstacles);
        return ("60x60, %d obstacles : BitSet=%d octets vs HashSet~%d octets (x%.1f), "
                + "4*int[%d]~%d octets").formatted(obstacles, bitsetBytes, hashSetBytes,
                        (double) hashSetBytes / bitsetBytes, g.size(), 16L * g.size());
    }

    public static String toMarkdown(List<Row> rows) {
        StringBuilder sb = new StringBuilder();
        sb.append("| Scenario | m | Algorithme | Trouve | Longueur | Visites | Temps moyen (ms) | Budget (ms) | OK |\n");
        sb.append("|---|---:|---|---:|---:|---:|---:|---:|---|\n");
        for (Row r : rows) {
            sb.append("| %s | %d | %s | %s | %d | %d | %.3f | %d | %s |\n"
                    .formatted(r.scenario, r.m, r.algorithm, r.found() ? "oui" : "non",
                            r.pathLength(), r.visited(), r.meanMillis(), r.budgetMillis(),
                            r.withinBudget() ? "OK" : "KO"));
        }
        return sb.toString();
    }

    public static void main(String[] args) {
        List<Row> rows = run();
        System.out.println(toMarkdown(rows));
        System.out.println(memoryReport());
        long violations = rows.stream().filter(r -> !r.withinBudget()).count();
        System.out.println("Contraintes respectees : " + (rows.size() - violations) + "/" + rows.size());
        if (violations > 0) {
            System.exit(1);
        }
    }

    private record Scenario(String name, Grid grid) {
        int m() { return grid.rows(); }
    }
}
