package com.miniprojet.robot;

import com.miniprojet.robot.algorithm.AStarPathFinder;
import com.miniprojet.robot.algorithm.BfsPathFinder;
import com.miniprojet.robot.algorithm.PathFinder;
import com.miniprojet.robot.algorithm.PathResult;
import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.Position;
import com.miniprojet.robot.view.GridView;
import javafx.animation.Animation;
import javafx.animation.KeyFrame;
import javafx.animation.Timeline;
import javafx.application.Application;
import javafx.geometry.Pos;
import javafx.scene.Scene;
import javafx.scene.control.*;
import javafx.scene.layout.BorderPane;
import javafx.scene.layout.HBox;
import javafx.scene.layout.VBox;
import javafx.stage.Stage;
import javafx.util.Duration;

import java.util.ArrayList;
import java.util.List;

/**
 * Application robot — Thème 2.
 *
 * Jour 1 (N1) : BFS + chemin affiché en ligne + animation du robot.
 * Jour 2 (N2) : clics pendant l'animation = obstacles dynamiques, replanification.
 * Jour 3 (N3) : choix BFS / A*, stats temps + cases visitées affichées.
 */
public class App extends Application {

    private Grid grid;
    private GridView gridView;
    private final List<Position> remainingPath = new ArrayList<>();
    private Timeline animation;
    private Label statsLabel;
    private ComboBox<String> algoChoice;

    @Override
    public void start(Stage stage) {
        grid = createDemoGrid();
        gridView = new GridView(grid);

        algoChoice = new ComboBox<>();
        algoChoice.getItems().addAll("BFS", "A*");
        algoChoice.setValue("A*");

        Button launchButton = new Button("Lancer le robot");
        launchButton.setOnAction(e -> launchRobot());
        Button pauseButton = new Button("Pause / Reprise");
        pauseButton.setOnAction(e -> togglePause());
        Button resetButton = new Button("Reset");
        resetButton.setOnAction(e -> reset());
        Button randomButton = new Button("Grille aléatoire");
        randomButton.setOnAction(e -> randomizeObstacles());

        ToggleGroup modeGroup = new ToggleGroup();
        RadioButton obstacleMode = new RadioButton("Obstacle");
        obstacleMode.setSelected(true);
        RadioButton startMode = new RadioButton("Départ");
        RadioButton goalMode = new RadioButton("Destination");
        obstacleMode.setToggleGroup(modeGroup);
        startMode.setToggleGroup(modeGroup);
        goalMode.setToggleGroup(modeGroup);

        gridView.setOnMouseClicked(event -> {
            Position clicked = gridView.cellAt(event.getX(), event.getY());
            if (clicked == null) {
                return;
            }
            applyClick(clicked, modeGroup.getSelectedToggle() == startMode,
                    modeGroup.getSelectedToggle() == goalMode);
            gridView.draw();
        });

        statsLabel = new Label("Choisis un algorithme puis « Lancer le robot ». "
                + "Pendant l'animation, clique pour ajouter/supprimer un obstacle.");

        HBox controls = new HBox(10, new Label("Algorithme :"), algoChoice,
                launchButton, pauseButton, resetButton, randomButton);
        controls.setAlignment(Pos.CENTER);
        HBox modes = new HBox(10, new Label("Clic ="), obstacleMode, startMode, goalMode);
        modes.setAlignment(Pos.CENTER);

        VBox top = new VBox(8, controls, modes);
        BorderPane root = new BorderPane();
        root.setTop(top);
        root.setCenter(gridView);
        root.setBottom(statsLabel);
        BorderPane.setAlignment(gridView, Pos.CENTER);
        BorderPane.setAlignment(statsLabel, Pos.CENTER);

        Scene scene = new Scene(root, 760, 640);
        stage.setTitle("Robot — recherche de chemin (BFS / A*)");
        stage.setScene(scene);
        stage.show();
    }

    private Grid createDemoGrid() {
        Grid g = new Grid(15, 20, new Position(1, 1), new Position(13, 18));
        applyDemoObstacles(g);
        return g;
    }

    private void applyDemoObstacles(Grid g) {
        g.clearObstacles();
        for (int r = 2; r < 11; r++) {
            g.addObstacle(new Position(r, 9));
        }
        // pas d'obstacle aux lignes 11-14, colonne 9 : ouverture en bas du mur vertical
        for (int c = 11; c < 17; c++) {
            g.addObstacle(new Position(5, c));
        }
        g.setStart(new Position(1, 1));
        g.setGoal(new Position(13, 18));
    }

    private void applyClick(Position clicked, boolean isStartMode, boolean isGoalMode) {
        if (isStartMode) {
            grid.setStart(clicked);
            gridView.setRobotPosition(clicked);
        } else if (isGoalMode) {
            grid.setGoal(clicked);
        } else if (grid.hasObstacle(clicked)) {
            grid.removeObstacle(clicked);
        } else {
            grid.addObstacle(clicked);
        }
    }

    private PathFinder selectedFinder() {
        return "BFS".equals(algoChoice.getValue()) ? new BfsPathFinder() : new AStarPathFinder();
    }

    private void launchRobot() {
        if (animation != null) {
            animation.stop();
        }
        grid.setStart(gridView.getRobotPosition());
        PathResult result = selectedFinder().find(grid);
        showStats(result);
        gridView.setPath(result.path());
        if (!result.found()) {
            statsLabel.setText(statsLabel.getText() + "  |  Aucun chemin trouvé.");
            return;
        }
        remainingPath.clear();
        remainingPath.addAll(result.path());
        animation = new Timeline(new KeyFrame(Duration.millis(180), e -> stepRobot()));
        animation.setCycleCount(Animation.INDEFINITE);
        animation.play();
    }

    private void stepRobot() {
        if (remainingPath.size() <= 1) {
            animation.stop();
            statsLabel.setText(statsLabel.getText() + "  |  Destination atteinte.");
            return;
        }
        Position next = remainingPath.get(1);
        if (!grid.isFree(next)) {
            // Niveau 2/3 : le chemin prévu est bloqué -> replanification
            grid.setStart(gridView.getRobotPosition());
            PathResult replanned = selectedFinder().find(grid);
            showStats(replanned);
            gridView.setPath(replanned.path());
            if (!replanned.found()) {
                animation.stop();
                statsLabel.setText(statsLabel.getText()
                        + "  |  Destination inaccessible pour le moment.");
                return;
            }
            remainingPath.clear();
            remainingPath.addAll(replanned.path());
            return;
        }
        remainingPath.remove(0);
        gridView.setRobotPosition(next);
    }

    private void showStats(PathResult result) {
        if (result.found()) {
            statsLabel.setText("%s : chemin=%d déplacements, cases visitées=%d, temps=%d ms"
                    .formatted(result.algorithmName(), result.pathLength(),
                            result.visitedCount(), result.timeMillis()));
        } else {
            statsLabel.setText("%s : aucun chemin (cases visitées=%d, temps=%d ms)"
                    .formatted(result.algorithmName(), result.visitedCount(), result.timeMillis()));
        }
    }

    private void togglePause() {
        if (animation == null) {
            return;
        }
        if (animation.getStatus() == Animation.Status.RUNNING) {
            animation.pause();
        } else {
            animation.play();
        }
    }

    private void reset() {
        if (animation != null) {
            animation.stop();
        }
        remainingPath.clear();
        applyDemoObstacles(grid);
        gridView.setRobotPosition(grid.getStart());
        gridView.setPath(List.of());
        gridView.draw();
        statsLabel.setText("Grille réinitialisée. Choisis un algorithme puis « Lancer le robot ».");
    }

    private void randomizeObstacles() {
        grid.clearObstacles();
        java.util.Random random = new java.util.Random();
        for (int r = 0; r < grid.getRows(); r++) {
            for (int c = 0; c < grid.getCols(); c++) {
                if (random.nextDouble() < 0.22) {
                    grid.addObstacle(new Position(r, c));
                }
            }
        }
        gridView.draw();
    }

    public static void main(String[] args) {
        launch(args);
    }
}
