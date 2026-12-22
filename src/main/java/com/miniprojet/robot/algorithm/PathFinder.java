package com.miniprojet.robot.algorithm;

import com.miniprojet.robot.model.Grid;

public interface PathFinder {

    /**
     * Budget temporel imposé par l'énoncé : le temps moyen de calcul ne doit pas
     * dépasser {@code m} ms pour une grille carrée de côté {@code m}
     * (ex. 60 ms pour 60×60), et augmente avec la dimension.
     */
    static long defaultBudgetMillis(Grid grid) {
        return Math.max(1L, Math.max(grid.rows(), grid.cols()));
    }

    /** Recherche avec le budget proportionnel à la taille de la grille. */
    default PathResult find(Grid grid) {
        return find(grid, defaultBudgetMillis(grid));
    }

    /**
     * Recherche avec contrainte de temps stricte : la boucle vérifie le chronomètre
     * à chaque itération et s'interrompt proprement via {@link PathResult#timedOut()}.
     */
    PathResult find(Grid grid, long timeBudgetMillis);
}
