# Navigation intelligente d'un robot — Mini-projet TP Algorithmique Avancée

Application JavaFX de recherche de **plus court chemin sous contrainte de temps** dans un environnement dynamique : grille carrée **60×60 minimum** (extensible à 80×80 / 100×100), obstacles modifiables en temps réel, replanification automatique et **sélection dynamique d'algorithme**.

## Prérequis et lancement

- JDK 25+ et Maven 3.9+ **ou** le wrapper fourni (`mvnw.cmd`).
- Sur Windows, si `JAVA_HOME` n'est pas défini :
  `$env:JAVA_HOME = "C:\Program Files\java\jdk-25"`

```powershell
.\mvnw.cmd javafx:run     # interface graphique
.\mvnw.cmd test           # 15 tests JUnit 5
java -cp target/classes com.miniprojet.robot.algorithm.Benchmark   # benchmark complet
```

> **Reprise / collègue :** le fichier [`MODIFICATIONS.md`](MODIFICATIONS.md) explique en détail tous les changements, leur justification et la marche à suivre pour tester le projet (y compris depuis OpenCode).

## Conformité aux exigences (`exiigence1.txt`)

| Exigence | Réponse apportée |
|---|---|
| Grille **≥ 60×60**, scaling mémoire maîtrisé | 60×60 par défaut, choix 60/80/100 ; indexation linéaire `int` + `BitSet` (474 octets pour 906 obstacles contre ≈ 72 Ko en `HashSet<Position>`) |
| Temps moyen **≤ m ms** (m = côté de la grille) | Budget `PathFinder.defaultBudgetMillis(grid) = m`, contrôle `System.nanoTime()` à chaque itération, interruption propre `timedOut()` ; **24/24 cas du benchmark conformes** (≤ 0,92 ms au lieu de 60–100 ms) |
| **Sélection dynamique** d'algorithme | `AdaptivePathFinder` : BFS par défaut (coût par nœud minimal), Bi-A* en zone dense et longue distance, A* en régime turbulent dense, bascule BFS sur dépassement de budget |
| **Algorithme et structures personnalisés** | `BidirectionalAStarPathFinder` (Bi-A* à condition d'arrêt exacte) + `CompactGridIndex` (tableaux primitifs + `BitSet`, zéro allocation de `Position` pendant la recherche) |
| Justification / démonstration | `docs/RAPPORT.md` (3 pages, chiffres réels) + bouton « Benchmark officiel » dans l'UI |

## Fonctionnalités de l'interface

- Choix de la taille (60/80/100) et de la stratégie (**Auto dynamique**, BFS, A*, Bi-A*).
- Clic pour ajouter/retirer un obstacle, déplacer le départ ou la destination ; **replanification en temps réel** et **reprise automatique** si un passage se rouvre.
- « Comparer les algorithmes » : ouvre une **fenêtre dédiée** avec longueur, cases visitées, temps d'exécution et **complexité spatiale + estimation mémoire** de chaque stratégie (le label du bas reste inchangé) ; « Benchmark officiel » (tableau complet 6 scénarios × 4 stratégies), « Afficher cases visitées », curseur de vitesse, Pause/Reprise, grille aléatoire, Reset.

## Arborescence

```
src/main/java/com/miniprojet/robot/
├── App.java                                   # UI JavaFX + animation + replanification
├── model/
│   ├── Position.java                          # record (row, col) + manhattanTo()
│   ├── CompactGridIndex.java                  # STRUCTURE PERSONNALISÉE : index int + BitSet
│   ├── Grid.java                              # invariants, voisins, isFree()
│   └── GridFactory.java                       # scénarios déterministes
├── algorithm/
│   ├── PathFinder.java                        # contrat + budget m ms
│   ├── PathResult.java                        # chemin + BitSet visité + temps + timedOut
│   ├── IndexSearchSupport.java                # reconstruction et heuristique sur index
│   ├── BfsPathFinder.java                     # file FIFO int[]
│   ├── AStarPathFinder.java                   # f = g + h (Manhattan)
│   ├── BidirectionalAStarPathFinder.java      # ALGORITHME PERSONNALISÉ (Bi-A*)
│   ├── AdaptivePathFinder.java                # SÉLECTION DYNAMIQUE
│   └── Benchmark.java                         # benchmark officiel (moyenne 20 mesures)
└── view/GridView.java                         # Canvas : grille, visités, chemin, marqueurs
src/test/java/com/miniprojet/robot/
├── BfsPathFinderTest.java
├── AStarPathFinderTest.java
└── GridAndBudgetTest.java
docs/RAPPORT.md                                # rapport technique 3 pages
ROADMAP.md                                     # planning 3 jours (N1/N2/N3)
architecture.mmd                               # diagramme d'architecture
```
