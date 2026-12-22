package com.miniprojet.robot;

import com.miniprojet.robot.algorithm.BfsPathFinder;
import com.miniprojet.robot.algorithm.PathResult;
import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.Position;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class BfsPathFinderTest {

    @Test
    void straightLineIsFound() {
        Grid grid = new Grid(3, 5, new Position(0, 0), new Position(0, 4));
        PathResult result = new BfsPathFinder().find(grid);
        assertTrue(result.found());
        assertEquals(4, result.pathLength());
        assertEquals(new Position(0, 0), result.path().get(0));
        assertEquals(new Position(0, 4), result.path().get(result.path().size() - 1));
    }

    @Test
    void detoursAroundAWall() {
        Grid grid = new Grid(3, 3, new Position(1, 0), new Position(1, 2));
        grid.addObstacle(new Position(1, 1));
        PathResult result = new BfsPathFinder().find(grid);
        assertTrue(result.found());
        assertEquals(4, result.pathLength());
        assertTrue(result.path().stream().allMatch(grid::isFree));
    }

    @Test
    void noPathWhenWallIsComplete() {
        Grid grid = new Grid(3, 3, new Position(1, 0), new Position(1, 2));
        grid.addObstacle(new Position(0, 1));
        grid.addObstacle(new Position(1, 1));
        grid.addObstacle(new Position(2, 1));
        PathResult result = new BfsPathFinder().find(grid);
        assertFalse(result.found());
    }
}
