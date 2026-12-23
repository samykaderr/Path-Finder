package com.miniprojet.robot.model;

/** Une case de la grille. row = ligne (0 en haut), col = colonne (0 a gauche). */
public record Position(int row, int col) {

    public int manhattanTo(Position other) {
        return Math.abs(this.row - other.row) + Math.abs(this.col - other.col);
    }
}
