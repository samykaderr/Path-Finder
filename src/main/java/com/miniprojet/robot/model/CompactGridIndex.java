package com.miniprojet.robot.model;

import java.util.Arrays;
import java.util.BitSet;
import java.util.stream.IntStream;

/**
 * Structure de donnees personnalisee : indexation lineaire d'une grille 2D en
 * un entier primitif + stockage compact des obstacles dans un {@link BitSet}.
 *
 * <p>Position (row, col) -> index = row * cols + col. Ainsi chaque case est
 * representee par un {@code int} (4 octets) au lieu d'un {@code Position}
 * (~24 octets + pointeur), et les obstacles occupent 1 bit par case au lieu
 * d'une entree de {@code HashSet<Position>} (~48-64 octets par obstacle).</p>
 *
 * <p>Pour une grille 60x60 (3 600 cases) : 450 octets pour le BitSet d'obstacles,
 * contre ~20 Ko pour un HashSet equivalent a 25 % d'obstacles. Les fabriques
 * {@link #newIntArray(int)} et {@link #newBitSet()} permettent aux algorithmes
 * de travailler sur des tableaux primitifs sans boxing.</p>
 */
public final class CompactGridIndex {

    private final int rows;
    private final int cols;
    private final int size;
    private final BitSet obstacles;

    public CompactGridIndex(int rows, int cols) {
        if (rows <= 0 || cols <= 0) {
            throw new IllegalArgumentException("Dimensions de grille invalides");
        }
        this.rows = rows;
        this.cols = cols;
        this.size = Math.multiplyExact(rows, cols);
        this.obstacles = new BitSet(size);
    }

    public int rows() { return rows; }
    public int cols() { return cols; }
    public int size() { return size; }

    public int index(int row, int col) {
        return row * cols + col;
    }

    public int index(Position p) {
        return p.row() * cols + p.col();
    }

    public int rowOf(int index) { return index / cols; }
    public int colOf(int index) { return index % cols; }
    public Position positionOf(int index) { return new Position(rowOf(index), colOf(index)); }

    public boolean inBounds(int row, int col) {
        return row >= 0 && row < rows && col >= 0 && col < cols;
    }

    public boolean hasObstacle(int index) { return obstacles.get(index); }
    public void setObstacle(int index, boolean blocked) { obstacles.set(index, blocked); }
    public void clearObstacles() { obstacles.clear(); }
    public int obstacleCount() { return obstacles.cardinality(); }

    /** Itere sur les index des obstacles sans allouer de collection intermediaire. */
    public IntStream obstacleIndices() { return obstacles.stream(); }

    /** Tableau primitif initialise (gScore, parent, files) sans boxing. */
    public int[] newIntArray(int initialValue) {
        int[] array = new int[size];
        if (initialValue != 0) {
            Arrays.fill(array, initialValue);
        }
        return array;
    }

    public BitSet newBitSet() { return new BitSet(size); }

    /** Empreinte memoire approximative du BitSet d'obstacles, en octets. */
    public long obstacleBitsBytes() {
        return (size + 7L) / 8L + 24L;
    }

    /** Estimation d'un HashSet&lt;Position&gt; equivalent, pour la comparaison du rapport. */
    public static long estimatedHashSetBytes(int obstacleCount) {
        // ~48 octets par Position + ~32 octets par noeud HashMap + ~8 octets/bucket
        return obstacleCount * 80L + 64L;
    }
}
