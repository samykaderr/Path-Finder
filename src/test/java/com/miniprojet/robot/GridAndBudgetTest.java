package com.miniprojet.robot;

import com.miniprojet.robot.algorithm.AdaptivePathFinder;
import com.miniprojet.robot.algorithm.AStarPathFinder;
import com.miniprojet.robot.algorithm.Benchmark;
import com.miniprojet.robot.algorithm.BfsPathFinder;
import com.miniprojet.robot.algorithm.BidirectionalAStarPathFinder;
import com.miniprojet.robot.algorithm.PathFinder;
import com.miniprojet.robot.algorithm.PathResult;
import com.miniprojet.robot.model.CompactGridIndex;
import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.GridFactory;
import com.miniprojet.robot.model.Position;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class GridAndBudgetTest {

    private static final List<PathFinder> ALL = List.of(
            new BfsPathFinder(), new AStarPathFinder(),
            new BidirectionalAStarPathFinder(), new AdaptivePathFinder());

    @Test
    void startEqualsGoalReturnsSingleCellPath() {
        Grid grid = new Grid(60, 60, new Position(2, 2), new Position(2, 2));
        for (PathFinder finder : ALL) {
            PathResult result = finder.find(grid);
            assertTrue(result.found());
            assertEquals(0, result.pathLength());
            assertEquals(List.of(new Position(2, 2)), result.path());
        }
    }

    @Test
    void gridNeverAllowsObstacleOnStartOrGoal() {
        Grid grid = new Grid(60, 60, new Position(0, 0), new Position(59, 59));
        grid.addObstacle(new Position(0, 0));
        grid.addObstacle(new Position(59, 59));
        grid.addObstacle(new Position(99, 99));
        assertFalse(grid.hasObstacle(new Position(0, 0)));
        assertFalse(grid.hasObstacle(new Position(59, 59)));
        assertFalse(grid.hasObstacle(new Position(99, 99)));

        grid.addObstacle(new Position(20, 20));
        grid.setStart(new Position(20, 20));
        assertFalse(grid.hasObstacle(new Position(20, 20)));
    }

    @Test
    void visitedCellsMatchVisitedCount() {
        Grid grid = GridFactory.demo(60);
        for (PathFinder finder : ALL) {
            PathResult result = finder.find(grid);
            assertTrue(result.found(), finder.getClass().getSimpleName());
            assertEquals(result.visitedCount(), result.visitedBits().cardinality());
            assertTrue(result.visitedCells(grid).containsAll(result.path()));
        }
    }

    @Test
    void tinyBudgetInterruptsSearchCleanly() {
        Grid grid = GridFactory.open(60);
        for (PathFinder finder : ALL) {
            PathResult result = finder.find(grid, 0);
            assertTrue(result.timedOut(), finder.getClass().getSimpleName());
            assertFalse(result.found());
        }
    }

    @Test
    void allAlgorithmsAgreeOnOptimalLengthAcrossScenarios() {
        List<Grid> grids = List.of(
                GridFactory.open(60),
                GridFactory.demo(60),
                GridFactory.wallWithGap(60),
                GridFactory.dense(60, 0.25),
                GridFactory.demo(80));
        for (Grid grid : grids) {
            int expected = new BfsPathFinder().find(grid).pathLength();
            for (PathFinder finder : ALL) {
                PathResult result = finder.find(grid);
                assertTrue(result.found(), finder.getClass().getSimpleName() + " sur " + grid.rows());
                assertEquals(expected, result.pathLength(),
                        finder.getClass().getSimpleName() + " doit etre optimal sur " + grid.rows() + "x" + grid.cols());
                assertTrue(result.path().stream().allMatch(grid::isFree));
            }
        }
    }

    @Test
    void budgetScalesWithGridSize() {
        assertEquals(60, PathFinder.defaultBudgetMillis(GridFactory.open(60)));
        assertEquals(100, PathFinder.defaultBudgetMillis(GridFactory.open(100)));
    }

    @Test
    void compactIndexIsConsistentAndMemoryEfficient() {
        CompactGridIndex storage = new CompactGridIndex(60, 60);
        for (int i = 0; i < storage.size(); i++) {
            assertEquals(new Position(i / 60, i % 60), storage.positionOf(i));
            assertEquals(i, storage.index(storage.positionOf(i)));
        }
        Grid g = GridFactory.dense(60, 0.25);
        assertTrue(storage.obstacleBitsBytes() < CompactGridIndex.estimatedHashSetBytes(g.obstacleCount()));
    }

    @Test
    void benchmarkRespectsOfficialTimeLimit() {
        List<Benchmark.Row> rows = Benchmark.run();
        assertEquals(24, rows.size());
        List<String> failures = rows.stream().filter(r -> !r.withinBudget())
                .map(r -> r.scenario() + "/" + r.algorithm() + "=" + String.format("%.2f", r.meanMillis())
                        + "ms (budget " + r.budgetMillis() + ", found=" + r.found() + ")")
                .toList();
        assertTrue(failures.isEmpty(), "Cas hors budget : " + failures);
        assertTrue(rows.stream().filter(r -> r.algorithm().equals("BidirectionalAStarPathFinder"))
                .allMatch(Benchmark.Row::found));
    }

    @Test
    void adaptiveFinderSwitchesStrategyAccordingToContext() {
        AdaptivePathFinder adaptive = new AdaptivePathFinder();
        PathResult open = adaptive.find(GridFactory.open(100));
        assertTrue(open.algorithmName().contains("BFS"), "Grille ouverte -> BFS (cout par noeud minimal)");

        adaptive.resetHistory();
        PathResult dense = adaptive.find(GridFactory.dense(60, 0.20));
        assertTrue(dense.algorithmName().contains("Bi-A*"), "Grille dense et longue distance -> Bi-A*");
        assertTrue(dense.found());

        adaptive.recordReplan();
        adaptive.recordReplan();
        adaptive.recordReplan();
        PathResult turbulent = adaptive.find(GridFactory.dense(60, 0.20));
        assertTrue(turbulent.algorithmName().contains("A*"), "Regime turbulent dense -> A* (front unique)");
    }
}
