package com.miniprojet.robot;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;
import java.util.Random;

import com.miniprojet.robot.algorithm.AStarPathFinder;
import com.miniprojet.robot.algorithm.AdaptivePathFinder;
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
import javafx.scene.control.Alert;
import javafx.scene.control.Button;
import javafx.scene.control.CheckBox;
import javafx.scene.control.ComboBox;
import javafx.scene.control.Label;
import javafx.scene.control.RadioButton;
import javafx.scene.control.Separator;
import javafx.scene.control.Slider;
import javafx.scene.control.TextArea;
import javafx.scene.control.Toggle;
import javafx.scene.control.ToggleGroup;
import javafx.scene.control.Tooltip;
import javafx.scene.layout.BorderPane;
import javafx.scene.layout.HBox;
import javafx.scene.layout.VBox;
import javafx.scene.text.Font;
import javafx.stage.Stage;
import javafx.util.Duration;

/**
 * Application robot - Theme 2 : navigation intelligente en environnement dynamique.
 *
 * <p>Grille 60x60 minimum (extensible a 80x80 / 100x100), budget temps m ms,
 * selection dynamique d'algorithme, Bi-A* personnalise et benchmark integre.</p>
 */
public class App extends Application {

    private static final int DEFAULT_SIZE = 60;
    private static final double DEFAULT_STEP_MILLIS = 80;
    private static final double MIN_STEP_MILLIS = 10;   // rapide
    private static final double MAX_STEP_MILLIS = 400;  // lent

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
    private ToggleGroup modeGroup;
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
        algoChoice.getItems().addAll("Auto (dynamique)", "BFS", "A*", "Bi-A* (personnalise)");
        algoChoice.setValue("Auto (dynamique)");

        sizeChoice = new ComboBox<>();
        sizeChoice.getItems().addAll(60, 80, 100,200);
        sizeChoice.setValue(DEFAULT_SIZE);
        sizeChoice.setOnAction(e -> rebuildGrid(sizeChoice.getValue()));

        Button launchButton = new Button("Lancer le robot");
        launchButton.setOnAction(e -> launchRobot());
        Button pauseButton = new Button("Pause / Reprise");
        pauseButton.setOnAction(e -> togglePause());
        Button resetButton = new Button("Reset");
        resetButton.setOnAction(e -> reset());
        Button randomButton = new Button("Obstacles aleatoires");
        randomButton.setOnAction(e -> randomizeObstacles());
        Button compareButton = new Button("Comparer les algorithmes");
        compareButton.setOnAction(e -> compareAlgorithms());
        Button benchmarkButton = new Button("Benchmark officiel");
        benchmarkButton.setOnAction(e -> runBenchmark());

        showVisitedCheck = new CheckBox("Afficher cases visitees");
        showVisitedCheck.setSelected(false);
        showVisitedCheck.setOnAction(e -> {
            if (!showVisitedCheck.isSelected()) {
                gridView.setVisitedBits(new BitSet());
            }
        });

        // Slider inverse : droite = plus rapide (delai court), gauche = plus lent (delai long).
        Slider speedSlider = new Slider(MIN_STEP_MILLIS, MAX_STEP_MILLIS,
                MIN_STEP_MILLIS + MAX_STEP_MILLIS - DEFAULT_STEP_MILLIS);
        speedSlider.setShowTickLabels(false);
        speedSlider.setShowTickMarks(false);
        speedSlider.setPrefWidth(140);
        speedSlider.setTooltip(new Tooltip("Vitesse du robot : - lent, + rapide"));
        speedSlider.valueProperty().addListener((obs, oldV, newV) ->
                updateAnimationSpeed(MIN_STEP_MILLIS + MAX_STEP_MILLIS - newV.doubleValue()));

        Button slowerButton = new Button("-");
        slowerButton.setTooltip(new Tooltip("Diminuer la vitesse"));
        slowerButton.setOnAction(e -> speedSlider.setValue(
                Math.max(speedSlider.getMin(), speedSlider.getValue() - 20)));

        Button fasterButton = new Button("+");
        fasterButton.setTooltip(new Tooltip("Augmenter la vitesse"));
        fasterButton.setOnAction(e -> speedSlider.setValue(
                Math.min(speedSlider.getMax(), speedSlider.getValue() + 20)));

        modeGroup = new ToggleGroup();
        RadioButton obstacleMode = new RadioButton("Obstacle");
        obstacleMode.setSelected(true);
        RadioButton startMode = new RadioButton("Depart");
        RadioButton goalMode = new RadioButton("Destination");
        obstacleMode.setToggleGroup(modeGroup);
        startMode.setToggleGroup(modeGroup);
        goalMode.setToggleGroup(modeGroup);
        installClickHandler();

        statsLabel = new Label("Grille 60x60 - budget " + PathFinder.defaultBudgetMillis(grid)
                + " ms. Clique pour ajouter/supprimer un obstacle, puis Lancer le robot.");

        // Bouton "Benchmark officiel" masque (fonctionnalite conservee dans le code).
        benchmarkButton.setVisible(false);
        benchmarkButton.setManaged(false);

        HBox controls = new HBox(8, new Label("Taille :"), sizeChoice,
                new Label("Algorithme :"), algoChoice,
                launchButton, pauseButton, resetButton, randomButton, compareButton);
        controls.setAlignment(Pos.CENTER);

        HBox modes = new HBox(10, new Label("Clic ="), obstacleMode, startMode, goalMode,
                new Separator(), showVisitedCheck, new Separator(),
                new Label("Vitesse"), slowerButton, speedSlider, fasterButton);
        modes.setAlignment(Pos.CENTER);

        VBox top = new VBox(8, controls, modes);
        root = new BorderPane();
        root.setTop(top);
        root.setCenter(gridView);
        root.setBottom(statsLabel);
        BorderPane.setAlignment(gridView, Pos.CENTER);
        BorderPane.setAlignment(statsLabel, Pos.CENTER);

        Scene scene = new Scene(root, 1120, 760);
        stage.setTitle("Robot - navigation dynamique 60x60 (BFS / A* / Bi-A* / Auto)");
        stage.setScene(scene);
        stage.show();
    }

    /** Re-attache le gestionnaire de clic apres remplacement de la GridView. */
    private void installClickHandler() {
        gridView.setOnMouseClicked(event -> {
            Position clicked = gridView.cellAt(event.getX(), event.getY());
            if (clicked == null) {
                return;
            }
            Toggle selected = modeGroup == null ? null : modeGroup.getSelectedToggle();
            boolean isStartMode = selected instanceof RadioButton rb && "Depart".equals(rb.getText());
            boolean isGoalMode = selected instanceof RadioButton rb && "Destination".equals(rb.getText());
            applyClick(clicked, isStartMode, isGoalMode);
        });
    }

    private void rebuildGrid(int size) {
        stopAnimation();
        remainingPath.clear();
        recentTimes.clear();
        adaptiveFinder.resetHistory();
        grid = GridFactory.demo(size);
        gridView = new GridView(grid);
        installClickHandler();
        root.setCenter(gridView);
        BorderPane.setAlignment(gridView, Pos.CENTER);
        statsLabel.setText("Grille " + size + "x" + size + " - budget "
                + PathFinder.defaultBudgetMillis(grid) + " ms. Lancer le robot.");
    }

    private void applyClick(Position clicked, boolean isStartMode, boolean isGoalMode) {
        if (isStartMode) {
            grid.setStart(clicked);
            gridView.setRobotPosition(clicked);
            stopAnimation();
            remainingPath.clear();
            gridView.setPath(List.of());
            gridView.setVisitedBits(new BitSet());
            statsLabel.setText("Depart deplace. Clique sur Lancer le robot.");
        } else if (isGoalMode) {
            grid.setGoal(clicked);
            gridView.setVisitedBits(new BitSet());
            gridView.draw();
            // Si une animation est en cours, la prochaine etape declenchera une replanification
            // si le chemin actuel ne mene plus a la nouvelle destination.
            if (animation != null && animation.getStatus() == Animation.Status.RUNNING) {
                waitingForPath = true;
            }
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
            case "Bi-A* (personnalise)" -> new BidirectionalAStarPathFinder();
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

    /** Replanifie depuis la position du robot ; reste en attente et reessaie si aucun chemin. */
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
            statsLabel.setText(statsLabel.getText() + "  |  Destination inaccessible pour le moment...");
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
                ? "%s : chemin=%d, visites=%d, temps=%.3f ms (budget %d ms, moyenne=%.3f ms)%s"
                        .formatted(result.algorithmName(), result.pathLength(), result.visitedCount(),
                                result.timeMillisExact(), currentBudget(), meanRecentMillis(), suffix)
                : "%s : %s, visites=%d, temps=%.3f ms (budget %d ms, moyenne=%.3f ms)%s"
                        .formatted(result.algorithmName(), result.timedOut() ? "budget depasse" : "aucun chemin",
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
     * Comparaison instantanee des 4 strategies sur la grille courante.
     * Les resultats sont affiches dans une fenetre dediee (et non plus dans statsLabel),
     * avec en plus la complexite spatiale et une estimation memoire pour la grille courante.
     */
    private void compareAlgorithms() {
        stopAnimation();
        grid.setStart(gridView.getRobotPosition());
        long budget = currentBudget();
        List<PathFinder> finders = List.of(new BfsPathFinder(), new AStarPathFinder(),
                new BidirectionalAStarPathFinder(), new AdaptivePathFinder());
        StringBuilder sb = new StringBuilder();
        sb.append("Grille %d x %d (V=%d cases), budget=%d ms - 1 mesure par strategie\n\n"
                .formatted(grid.rows(), grid.cols(), grid.size(), budget));
        sb.append("Legende : len = nb de deplacements ; visites = cases explorees ; ")
          .append("espace = complexite spatiale (O(V)) + estimation memoire des structures\n\n");
        PathResult best = null;
        for (PathFinder finder : finders) {
            PathResult r = finder.find(grid, budget);
            String status = r.found() ? "len=" + r.pathLength() : (r.timedOut() ? "timeout" : "aucun");
            sb.append("%s: %s, visites=%d, %.2f ms, espace=%s\n"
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
     * Complexite spatiale asymptotique + estimation concrete des tableaux/BitSet
     * alloues pour la grille courante (V = grid.size() cases).
     * Pour "Auto", la complexite est celle de l'algorithme effectivement retenu.
     */
    private String spaceComplexity(PathFinder finder, PathResult r) {
        int v = grid.size();
        int bitSetBytes = (int) grid.storage().obstacleBitsBytes(); // ceil(V/8) + overhead
        String bfs = "O(V) ~ %.1f Ko (2*int[V] + BitSet)".formatted((8.0 * v + bitSetBytes) / 1024.0);
        String astar = "O(V) ~ %.1f Ko + tas".formatted((8.0 * v + bitSetBytes) / 1024.0);
        String biAstar = "O(V) ~ %.1f Ko + 2*tas".formatted((16.0 * v + 2.0 * bitSetBytes) / 1024.0);
        if (finder instanceof BfsPathFinder) return bfs;
        if (finder instanceof AStarPathFinder) return astar;
        if (finder instanceof BidirectionalAStarPathFinder) return biAstar;
        String chosen = r.algorithmName().replace("Auto:", "");
        return "O(V) (delegue a %s : %s)".formatted(chosen,
                switch (chosen) {
                    case "Bi-A*" -> biAstar;
                    case "A*" -> astar;
                    default -> bfs;
                });
    }

    /** Fenetre externe reutilisable affichant le comparatif sans toucher au label du bas. */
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
            comparisonWindow.setTitle("Comparaison des algorithmes - BFS / A* / Bi-A* / Auto");
            comparisonWindow.setScene(new Scene(box, 900, 300));
        } else {
            comparisonArea.setText(content);
        }
        comparisonWindow.show();
        comparisonWindow.toFront();
    }

    /** Lance le benchmark officiel en tache de fond et affiche le tableau complet. */
    private void runBenchmark() {
        statsLabel.setText("Benchmark en cours (60x60 a 100x100, 20 mesures par cas)...");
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
                    + "\n\nContraintes respectees : " + ok + "/" + rows.size();
            Alert alert = new Alert(Alert.AlertType.INFORMATION);
            alert.setTitle("Benchmark officiel");
            alert.setHeaderText("Temps moyen par algorithme (limite = m ms)");
            TextArea area = new TextArea(report);
            area.setEditable(false);
            area.setPrefRowCount(22);
            area.setPrefWidth(780);
            alert.getDialogPane().setContent(area);
            alert.showAndWait();
            statsLabel.setText("Benchmark termine : " + ok + "/" + rows.size()
                    + " cas dans la limite de temps. " + Benchmark.memoryReport());
        }));
        task.setOnFailed(e -> Platform.runLater(() ->
                statsLabel.setText("Echec du benchmark : " + task.getException().getMessage())));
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
        installClickHandler();
        root.setCenter(gridView);
        BorderPane.setAlignment(gridView, Pos.CENTER);
        statsLabel.setText("Grille reinitialisee (" + grid.rows() + "x" + grid.cols()
                + ") - budget " + currentBudget() + " ms.");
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
        statsLabel.setText("Obstacles aleatoires (25 %) generes. Lancer le robot.");
    }

    public static void main(String[] args) {
        launch(args);
    }
}
