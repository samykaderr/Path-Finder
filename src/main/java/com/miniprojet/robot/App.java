package com.miniprojet.robot;

import com.miniprojet.robot.algorithm.AdaptivePathFinder;
import com.miniprojet.robot.algorithm.AStarPathFinder;
import com.miniprojet.robot.algorithm.Benchmark;
import com.miniprojet.robot.algorithm.BfsPathFinder;
import com.miniprojet.robot.algorithm.BidirectionalAStarPathFinder;
import com.miniprojet.robot.algorithm.PathFinder;
import com.miniprojet.robot.algorithm.PathResult;
import com.miniprojet.robot.model.Grid;
import com.miniprojet.robot.model.GridFactory;
import com.miniprojet.robot.model.Position;
import com.miniprojet.robot.view.GridView;
import javafx.animation.Animation;
import javafx.animation.KeyFrame;
import javafx.animation.Timeline;
import javafx.application.Application;
import javafx.application.Platform;
import javafx.concurrent.Task;
import javafx.geometry.Insets;
import javafx.geometry.Pos;
import javafx.scene.Scene;
import javafx.scene.control.*;
import javafx.scene.text.Font;
import javafx.scene.layout.BorderPane;
import javafx.scene.layout.HBox;
import javafx.scene.layout.VBox;
import javafx.stage.Stage;
import javafx.util.Duration;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;
import java.util.Random;

/**
 * Application robot — Thème 2 : navigation intelligente en environnement dynamique.
 *
 * <p>Grille 60×60 minimum ( extensible à 80×80 / 100×100 ), budget temps m ms,
 * sélection dynamique d'algorithme, Bi-A* personnalisé et benchmark intégré.</p>
 */
public class App extends Application {

    private static final int DEFAULT_SIZE = 60;
    private static final double DEFAULT_STEP_MILLIS = 80;

    private Grid grid;
    private GridView gridView;
    private final List<Position> remainingPath = new ArrayList<>();
    private final List<Double> recentTimes = new ArrayList<>();
    private final AdaptivePathFinder adaptiveFinder = new AdaptivePathFinder();
    private Timeline animation;
    private Label statsLabel;
    private ComboBox<String> algoChoice;
    private ComboBox<Integer> sizeChoice;
    private CheckBox showVisitedCheck;
    private BorderPane root;
    private Stage comparisonWindow;
    private TextArea comparisonArea;
    private double stepMillis = DEFAULT_STEP_MILLIS;
    private boolean waitingForPath;

    @Override
    public void start(Stage stage) {
        grid = GridFactory.demo(DEFAULT_SIZE);
        gridView = new GridView(grid);

        algoChoice = new ComboBox<>();
        algoChoice.getItems().addAll("Auto (dynamique)", "BFS", "A*", "Bi-A* (personnalisé)");
        algoChoice.setValue("Auto (dynamique)");

        sizeChoice = new ComboBox<>();
        sizeChoice.getItems().addAll(60, 80, 100);
        sizeChoice.setValue(DEFAULT_SIZE);
        sizeChoice.setOnAction(e -> rebuildGrid(sizeChoice.getValue()));

        Button launchButton = new Button("Lancer le robot");
        launchButton.setOnAction(e -> launchRobot());
        Button pauseButton = new Button("Pause / Reprise");
        pauseButton.setOnAction(e -> togglePause());
        Button resetButton = new Button("Reset");
        resetButton.setOnAction(e -> reset());
        Button randomButton = new Button("Obstacles aléatoires");
        randomButton.setOnAction(e -> randomizeObstacles());
        Button compareButton = new Button("Comparer les algorithmes");
        compareButton.setOnAction(e -> compareAlgorithms());
        Button benchmarkButton = new Button("Benchmark officiel");
        benchmarkButton.setOnAction(e -> runBenchmark());

        showVisitedCheck = new CheckBox("Afficher cases visitées");
        showVisitedCheck.setSelected(false);
        showVisitedCheck.setOnAction(e -> {
            if (!showVisitedCheck.isSelected()) {
                gridView.setVisitedBits(new BitSet());
            }
        });

        Slider speedSlider = new Slider(30, 400, DEFAULT_STEP_MILLIS);
        speedSlider.setShowTickLabels(false);
        speedSlider.setShowTickMarks(false);
        speedSlider.setPrefWidth(110);
        speedSlider.valueProperty().addListener((obs, oldV, newV) -> updateAnimationSpeed(newV.doubleValue()));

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
        });

        statsLabel = new Label("Grille 60×60 — budget " + PathFinder.defaultBudgetMillis(grid)
                + " ms. Clique pour ajouter/supprimer un obstacle, puis « Lancer le robot ».");

        HBox controls = new HBox(8, new Label("Taille :"), sizeChoice,
                new Label("Algorithme :"), algoChoice,
                launchButton, pauseButton, resetButton, randomButton, compareButton, benchmarkButton);
        controls.setAlignment(Pos.CENTER);
        HBox modes = new HBox(10, new Label("Clic ="), obstacleMode, startMode, goalMode,
                new Separator(), showVisitedCheck, new Separator(), new Label("Vitesse"), speedSlider);
        modes.setAlignment(Pos.CENTER);

        VBox top = new VBox(8, controls, modes);
        root = new BorderPane();
        root.setTop(top);
        root.setCenter(gridView);
        root.setBottom(statsLabel);
        BorderPane.setAlignment(gridView, Pos.CENTER);
        BorderPane.setAlignment(statsLabel, Pos.CENTER);

        Scene scene = new Scene(root, 1120, 760);
        stage.setTitle("Robot — navigation dynamique 60×60 (BFS / A* / Bi-A* / Auto)");
        stage.setScene(scene);
        stage.show();
    }

    private void rebuildGrid(int size) {
        stopAnimation();
        remainingPath.clear();
        recentTimes.clear();
        adaptiveFinder.resetHistory();
        grid = GridFactory.demo(size);
        gridView = new GridView(grid);
        root.setCenter(gridView);
        BorderPane.setAlignment(gridView, Pos.CENTER);
        statsLabel.setText("Grille " + size + "×" + size + " — budget "
                + PathFinder.defaultBudgetMillis(grid) + " ms. « Lancer le robot ».");
    }

    private void applyClick(Position clicked, boolean isStartMode, boolean isGoalMode) {
        if (isStartMode) {
            grid.setStart(clicked);
            gridView.setRobotPosition(clicked);
            stopAnimation();
            remainingPath.clear();
            gridView.setPath(List.of());
            gridView.setVisitedBits(new BitSet());
            statsLabel.setText("Départ déplacé. Clique sur « Lancer le robot ».");
        } else if (isGoalMode) {
            grid.setGoal(clicked);
            gridView.setVisitedBits(new BitSet());
        } else if (clicked.equals(gridView.getRobotPosition()) || clicked.equals(grid.getGoal())) {
            return; // pas d'obstacle sur le robot ni sur la destination
        } else if (grid.hasObstacle(clicked)) {
            grid.removeObstacle(clicked);
        } else {
            grid.addObstacle(clicked);
        }
        gridView.draw();
    }

    private PathFinder selectedFinder() {
        return switch (algoChoice.getValue()) {
            case "BFS" -> new BfsPathFinder();
            case "A*" -> new AStarPathFinder();
            case "Bi-A* (personnalisé)" -> new BidirectionalAStarPathFinder();
            default -> adaptiveFinder;
        };
    }

    private long currentBudget() {
        return PathFinder.defaultBudgetMillis(grid);
    }

    private void launchRobot() {
        stopAnimation();
        grid.setStart(gridView.getRobotPosition());
        PathResult result = selectedFinder().find(grid, currentBudget());
        recordTime(result);
        showStats(result, "");
        gridView.setPath(result.path());
        updateVisitedDisplay(result);
        if (result.timedOut() || !result.found()) {
            return;
        }
        remainingPath.clear();
        remainingPath.addAll(result.path());
        waitingForPath = false;
        startTimeline();
    }

    private void recordTime(PathResult result) {
        recentTimes.add(result.timeNanos() / 1_000_000.0);
        if (recentTimes.size() > 10) {
            recentTimes.remove(0);
        }
    }

    private double meanRecentMillis() {
        if (recentTimes.isEmpty()) {
            return 0;
        }
        return recentTimes.stream().mapToDouble(Double::doubleValue).average().orElse(0);
    }

    private void startTimeline() {
        animation = new Timeline(new KeyFrame(Duration.millis(stepMillis), e -> stepRobot()));
        animation.setCycleCount(Animation.INDEFINITE);
        animation.play();
    }

    private void stepRobot() {
        if (waitingForPath) {
            replan(true);
            return;
        }
        if (remainingPath.size() <= 1) {
            stopAnimation();
            statsLabel.setText(statsLabel.getText() + "  |  Destination atteinte.");
            return;
        }
        Position next = remainingPath.get(1);
        if (!grid.isFree(next)) {
            replan(false);
            return;
        }
        remainingPath.remove(0);
        gridView.setRobotPosition(next);
    }

    /** Replanifie depuis la position du robot ; reste en attente et réessaie si aucun chemin. */
    private void replan(boolean wasWaiting) {
        grid.setStart(gridView.getRobotPosition());
        adaptiveFinder.recordReplan();
        PathResult replanned = selectedFinder().find(grid, currentBudget());
        recordTime(replanned);
        showStats(replanned, wasWaiting ? " (reprise)" : " (replanification)");
        gridView.setPath(replanned.path());
        updateVisitedDisplay(replanned);
        if (replanned.timedOut()) {
            stopAnimation();
            return;
        }
        if (!replanned.found()) {
            waitingForPath = true;
            remainingPath.clear();
            statsLabel.setText(statsLabel.getText() + "  |  Destination inaccessible pour le moment…");
            return;
        }
        waitingForPath = false;
        remainingPath.clear();
        remainingPath.addAll(replanned.path());
    }

    private void updateVisitedDisplay(PathResult result) {
        gridView.setVisitedBits(showVisitedCheck.isSelected() ? result.visitedBits() : new BitSet());
    }

    private void showStats(PathResult result, String suffix) {
        String base = result.found()
                ? "%s : chemin=%d, visitées=%d, temps=%.3f ms (budget %d ms, moyenne=%.3f ms)%s"
                        .formatted(result.algorithmName(), result.pathLength(), result.visitedCount(),
                                result.timeMillisExact(), currentBudget(), meanRecentMillis(), suffix)
                : "%s : %s, visitées=%d, temps=%.3f ms (budget %d ms, moyenne=%.3f ms)%s"
                        .formatted(result.algorithmName(), result.timedOut() ? "budget dépassé" : "aucun chemin",
                                result.visitedCount(), result.timeMillisExact(), currentBudget(),
                                meanRecentMillis(), suffix);
        statsLabel.setText(base);
    }

    private void updateAnimationSpeed(double millisPerStep) {
        stepMillis = millisPerStep;
        if (animation == null) {
            return;
        }
        boolean running = animation.getStatus() == Animation.Status.RUNNING;
        animation.stop();
        animation.getKeyFrames().setAll(new KeyFrame(Duration.millis(stepMillis), e -> stepRobot()));
        if (running) {
            animation.play();
        }
    }

    /**
     * Comparaison instantanée des 4 stratégies sur la grille courante.
     * Les résultats sont affichés dans une fenêtre dédiée (et non plus dans statsLabel),
     * avec en plus la complexité spatiale et une estimation mémoire pour la grille courante.
     */
    private void compareAlgorithms() {
        stopAnimation();
        grid.setStart(gridView.getRobotPosition());
        long budget = currentBudget();
        List<PathFinder> finders = List.of(new BfsPathFinder(), new AStarPathFinder(),
                new BidirectionalAStarPathFinder(), new AdaptivePathFinder());
        StringBuilder sb = new StringBuilder();
        sb.append("Grille %d×%d (V=%d cases), budget=%d ms — 1 mesure par stratégie\n\n"
                .formatted(grid.rows(), grid.cols(), grid.size(), budget));
        sb.append("Légende : len = nb de déplacements ; visités = cases explorées ; ")
          .append("espace = complexité spatiale (O(V)) + estimation mémoire des structures\n\n");
        PathResult best = null;
        for (PathFinder finder : finders) {
            PathResult r = finder.find(grid, budget);
            String status = r.found() ? "len=" + r.pathLength() : (r.timedOut() ? "timeout" : "aucun");
            sb.append("%s: %s, visités=%d, %.2f ms, espace=%s\n"
                    .formatted(finder.getClass().getSimpleName(), status,
                            r.visitedCount(), r.timeMillisExact(), spaceComplexity(finder, r)));
            if (best == null || (r.found() && (!best.found() || r.visitedCount() < best.visitedCount()))) {
                best = r;
            }
        }
        showComparisonWindow(sb.toString());
        if (best != null) {
            gridView.setPath(best.path());
            updateVisitedDisplay(best);
        }
    }

    /**
     * Complexité spatiale asymptotique + estimation concrète des tableaux/BitSet
     * alloués pour la grille courante (V = grid.size() cases).
     * Pour « Auto », la complexité est celle de l'algorithme effectivement retenu.
     */
    private String spaceComplexity(PathFinder finder, PathResult r) {
        int v = grid.size();
        int bitSetBytes = (int) grid.storage().obstacleBitsBytes(); // ceil(V/8) + 24
        String bfs = "O(V) ≈ %.1f Ko (2×int[V] + BitSet)".formatted((8.0 * v + bitSetBytes) / 1024.0);
        String astar = "O(V) ≈ %.1f Ko + tas".formatted((8.0 * v + bitSetBytes) / 1024.0);
        String biAstar = "O(V) ≈ %.1f Ko + 2×tas".formatted((16.0 * v + 2.0 * bitSetBytes) / 1024.0);
        if (finder instanceof BfsPathFinder) return bfs;
        if (finder instanceof AStarPathFinder) return astar;
        if (finder instanceof BidirectionalAStarPathFinder) return biAstar;
        String chosen = r.algorithmName().replace("Auto:", "");
        return "O(V) (délégé à %s : %s)".formatted(chosen,
                switch (chosen) {
                    case "Bi-A*" -> biAstar;
                    case "A*" -> astar;
                    default -> bfs;
                });
    }

    /** Fenêtre externe réutilisable affichant le comparatif sans toucher au label du bas. */
    private void showComparisonWindow(String content) {
        if (comparisonWindow == null) {
            comparisonArea = new TextArea(content);
            comparisonArea.setEditable(false);
            comparisonArea.setWrapText(false);
            comparisonArea.setFont(Font.font("Consolas", 12));
            comparisonArea.setPrefRowCount(10);
            comparisonArea.setPrefColumnCount(100);

            VBox box = new VBox(10,
                    new Label("Comparaison des algorithmes sur la grille courante"), comparisonArea);
            box.setPadding(new Insets(12));

            comparisonWindow = new Stage();
            comparisonWindow.setTitle("Comparaison des algorithmes — BFS / A* / Bi-A* / Auto");
            comparisonWindow.setScene(new Scene(box, 900, 300));
        } else {
            comparisonArea.setText(content);
        }
        comparisonWindow.show();
        comparisonWindow.toFront();
    }

    /** Lance le benchmark officiel en tâche de fond et affiche le tableau complet. */
    private void runBenchmark() {
        statsLabel.setText("Benchmark en cours (60×60 à 100×100, 20 mesures par cas)…");
        Task<List<Benchmark.Row>> task = new Task<>() {
            @Override
            protected List<Benchmark.Row> call() {
                return Benchmark.run();
            }
        };
        task.setOnSucceeded(e -> Platform.runLater(() -> {
            List<Benchmark.Row> rows = task.getValue();
            long ok = rows.stream().filter(Benchmark.Row::withinBudget).count();
            String report = Benchmark.toMarkdown(rows) + "\n\n" + Benchmark.memoryReport()
                    + "\n\nContraintes respectées : " + ok + "/" + rows.size();
            Alert alert = new Alert(Alert.AlertType.INFORMATION);
            alert.setTitle("Benchmark officiel");
            alert.setHeaderText("Temps moyen par algorithme (limite = m ms)");
            TextArea area = new TextArea(report);
            area.setEditable(false);
            area.setPrefRowCount(22);
            area.setPrefWidth(780);
            alert.getDialogPane().setContent(area);
            alert.showAndWait();
            statsLabel.setText("Benchmark terminé : " + ok + "/" + rows.size()
                    + " cas dans la limite de temps. " + Benchmark.memoryReport());
        }));
        task.setOnFailed(e -> Platform.runLater(() ->
                statsLabel.setText("Échec du benchmark : " + task.getException().getMessage())));
        Thread thread = new Thread(task, "benchmark");
        thread.setDaemon(true);
        thread.start();
    }

    private void stopAnimation() {
        if (animation != null) {
            animation.stop();
        }
        waitingForPath = false;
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
        stopAnimation();
        remainingPath.clear();
        recentTimes.clear();
        adaptiveFinder.resetHistory();
        grid = GridFactory.demo(sizeChoice.getValue());
        gridView = new GridView(grid);
        root.setCenter(gridView);
        BorderPane.setAlignment(gridView, Pos.CENTER);
        statsLabel.setText("Grille réinitialisée (" + grid.rows() + "×" + grid.cols()
                + ") — budget " + currentBudget() + " ms.");
    }

    private void randomizeObstacles() {
        stopAnimation();
        remainingPath.clear();
        grid.clearObstacles();
        Random random = new Random();
        for (int r = 0; r < grid.rows(); r++) {
            for (int c = 0; c < grid.cols(); c++) {
                Position p = new Position(r, c);
                if (!p.equals(grid.getStart()) && !p.equals(grid.getGoal())
                        && !p.equals(gridView.getRobotPosition()) && random.nextDouble() < 0.25) {
                    grid.addObstacle(p);
                }
            }
        }
        gridView.setPath(List.of());
        gridView.setVisitedBits(new BitSet());
        gridView.draw();
        statsLabel.setText("Obstacles aléatoires (25 %) générés. « Lancer le robot ».");
    }

    public static void main(String[] args) {
        launch(args);
    }
}
