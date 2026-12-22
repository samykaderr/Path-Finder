package com.miniprojet.robot;

import com.miniprojet.robot.algorithm.AStarPathFinder;
import com.miniprojet.robot.algorithm.BfsPathFinder;
import com.miniprojet.robot.algorithm.PathResult;
import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.Position;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class AStarPathFinderTest {

    private Grid labyrinth() {
        Grid grid = new Grid(7, 9, new Position(0, 0), new Position(6, 8));
        for (int r = 0; r < 6; r++) {
            grid.addObstacle(new Position(r, 4));
        }
        grid.addObstacle(new Position(3, 2));
        grid.addObstacle(new Position(4, 2));
        return grid;
    }

    @Test
    void aStarFindsOptimalPathLikeBfs() {
        Grid grid = labyrinth();
        PathResult bfs = new BfsPathFinder().find(grid);
        PathResult astar = new AStarPathFinder().find(grid);
        assertTrue(astar.found());
        assertEquals(bfs.pathLength(), astar.pathLength(),
                "Sur grille non pondérée, A* (Manhattan admissible) doit égaler BFS en longueur");
        assertTrue(astar.path().stream().allMatch(grid::isFree));
    }

    @Test
    void aStarVisitsFewerCellsThanBfs() {
        Grid grid = new Grid(20, 20, new Position(0, 0), new Position(19, 19));
        PathResult bfs = new BfsPathFinder().find(grid);
        PathResult astar = new AStarPathFinder().find(grid);
        assertTrue(astar.visitedCount() <= bfs.visitedCount(),
                "A* guidé ne doit pas visiter plus de cases que BFS ici");
    }

    @Test
    void aStarReportsNoPathWhenBlocked() {
        Grid grid = new Grid(3, 3, new Position(0, 0), new Position(2, 2));
        grid.addObstacle(new Position(0, 1));
        grid.addObstacle(new Position(1, 0));
        assertFalse(new AStarPathFinder().find(grid).found());
    }
}
