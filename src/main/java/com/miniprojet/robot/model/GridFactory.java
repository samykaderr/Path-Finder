package com.miniprojet.robot.model;

import java.util.Random;

/** Generateurs de grilles deterministes pour la demo et le benchmark officiel. */
public final class GridFactory {

    private GridFactory() {}

    /** Grille de demonstration carree m x m (m >= 60) avec murs et ouvertures. */
    public static Grid demo(int m) {
        Grid g = new Grid(m, m, new Position(1, 1), new Position(m - 2, m - 2));
        int mid = m / 2;
        for (int r = 1; r < m - 1; r++) {
            if (r != m / 4 && r != 3 * m / 4) {
                g.addObstacle(new Position(r, mid));
            }
        }
        int h = m / 3;
        for (int c = 1; c < m - 1; c++) {
            if (c != m / 5 && c != 4 * m / 5) {
                g.addObstacle(new Position(h, c));
            }
        }
        // Quelques ilots pour rendre la replanification dynamique parlante.
        for (int i = 2; i < 6; i++) {
            g.addObstacle(new Position(m - i, mid + i));
            g.addObstacle(new Position(m - i, mid + i + 1));
        }
        return g;
    }

    public static Grid open(int m) {
        return new Grid(m, m, new Position(0, 0), new Position(m - 1, m - 1));
    }

    /** Mur complet avec une seule ouverture : scenario de pire cas pour A*. */
    public static Grid wallWithGap(int m) {
        Grid g = new Grid(m, m, new Position(0, 0), new Position(m - 1, m - 1));
        int mid = m / 2;
        for (int r = 0; r < m; r++) {
            if (r != 0) {
                g.addObstacle(new Position(r, mid));
            }
        }
        return g;
    }

    /** Obstacles aleatoires reproductibles (densite ~ 25 %). */
    public static Grid dense(int m, double density) {
        Grid g = new Grid(m, m, new Position(0, 0), new Position(m - 1, m - 1));
        Random random = new Random(20261222L);
        for (int r = 0; r < m; r++) {
            for (int c = 0; c < m; c++) {
                if (random.nextDouble() < density) {
                    g.addObstacle(new Position(r, c));
                }
            }
        }
        return g;
    }
}
