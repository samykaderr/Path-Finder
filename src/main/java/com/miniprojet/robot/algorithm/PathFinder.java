package com.miniprojet.robot.algorithm;

import com.miniprojet.robot.model.Grid;

public interface PathFinder {

    /**
     * Recherche un chemin de {@code grid.getStart()} vers {@code grid.getGoal()}
     * en évitant les obstacles actuels de la grille.
     */
    PathResult find(Grid grid);
}
