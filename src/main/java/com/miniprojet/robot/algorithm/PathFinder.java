package com.miniprojet.robot.algorithm;

import com.miniprojet.robot.model.Grid;

public interface PathFinder {

    /**
     * Budget temporel impose par l'enonce : le temps moyen de calcul ne doit pas
     * depasser {@code m} ms pour une grille carree de cote {@code m}
     * (ex. 60 ms pour 60x60), et augmente avec la dimension.
     */
    static long defaultBudgetMillis(Grid grid) {
        return Math.max(1L, Math.max(grid.rows(), grid.cols()));
    }

    /** Recherche avec le budget proportionnel a la taille de la grille. */
    default PathResult find(Grid grid) {
        return find(grid, defaultBudgetMillis(grid));
    }

    /**
     * Recherche avec contrainte de temps stricte : la boucle verifie le chronometre
     * a chaque iteration et s'interrompt proprement via {@link PathResult#timedOut()}.
     */
    PathResult find(Grid grid, long timeBudgetMillis);
}
