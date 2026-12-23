# Explication détaillée des modifications — Path-Finder

> **À l'attention de mon collègue :** ce fichier recapitule de A à Z l'état initial du projet, les exigences réelles, l'analyse critique, **chaque modification apportée et sa justification**, ainsi que la marche à suivre pour tester le résultat. Tu peux ouvrir ce fichier directement dans **OpenCode** (ouvrir le dossier du projet, puis `MODIFICATIONS.md`) et demander à l'assistant de t'expliquer un point précis, de relancer les tests ou de vérifier une fonction.

---

## 1. Contexte et exigences réelles

Le projet est un TP d'algorithmique avancée (**Thème 2 : navigation intelligente d'un robot en environnement dynamique**), écrit en **Java 21 + JavaFX 21 + Maven**, avec **JUnit 5**, découpé en `model` / `algorithm` / `view` + `App.java`.

Le cahier des charges fourni (`exiigence1.txt`, également résumé dans `README.md`) impose :

| Exigence | Détail |
|---|---|
| Taille de grille | **60 × 60 minimum**, encouragement à aller au-delà (mémoire maîtrisée) |
| Contrainte temporelle | **Temps moyen ≤ m ms**, où `m` est le côté de la grille carrée → **60 ms pour 60×60**, 80 ms pour 80×80, 100 ms pour 100×100 |
| Structures de données | Libres, mais **choix justifié et adapté** |
| Algorithmes | Libres, mais justifiés ; **la sélection dynamique** (choisir/basculer selon la situation) est valorisée à l'évaluation |
| Originalité | **Algorithme et structures personnalisées** fortement valorisés, avec efficacité démontrée |
| Critères notés | Objectifs du niveau, temps d'exécution, mémoire, pertinence des choix, originalité, passage à l'échelle |

---

## 2. État initial : ce qui ne allait pas

### Points forts du socle d'origine
- Séparation propre `model` / `algorithm` / `view`, interface `PathFinder` rendant BFS et A* interchangeables.
- BFS optimal et A* avec heuristique de Manhattan admissible (grille 4-directions à coût uniforme).
- `record` pour `Position` et `PathResult`, `Set<Position>` pour les obstacles.
- 6 tests JUnit de base, animation JavaFX pas à pas, replanification sur obstacle bloquant.

### Problèmes relevés (avant modification)

| Criticité | Problème | Conséquence |
|---|---|---|
| **Bloquant** | Grille par défaut `15×20`, scénarios de test 5×5 / 30×30 | Non conforme à **60×60 minimum** |
| **Bloquant** | Budget temps arbitraire `100 ms`, mesure sans vraie interruption | Non conforme à **m ms**, pas de coupure stricte |
| **Bloquant** | Pas de sélection dynamique, pas d'algorithme ni de structure personnalisée | Points majeurs de l'énoncé non couverts |
| **Élevée** | `HashSet<Position>` pour les obstacles **et** `Set<Position>` de toutes les cases visitées dans `PathResult` | ~72 Ko pour 906 obstacles ; **6,2 s** pour le benchmark complet et **125 ms** sur 100×100 → **hors budget** |
| **Élevée** | `animation.stop()` définitif si la destination devient inaccessible | Aucune reprise automatique quand un passage se rouvre |
| **Élevée** | `setStart` / `setGoal` / `addObstacle` sans validation | `start`/`goal` hors bornes ou sur un obstacle possibles |
| **Moyenne** | A* réinsérait des voisins déjà visités ; `start == goal` non testé | Travail inutile, cas limite non couvert |
| **Moyenne** | `randomizeObstacles()` ne stoppait pas l'animation ; obstacle posable sur le robot | Désynchronisation de l'affichage |
| **Basse** | Sources UTF-16LE avec BOM alors que `pom.xml` déclare UTF-8 | Portabilité réduite |

---

## 3. Résumé des modifications (avant → après)

| Aspect | Avant | Après |
|---|---|---|
| Grille | `15×20` | **60×60 par défaut**, sélecteur 60 / 80 / 100 |
| Budget | `100 ms` fixe, non contraignant | **`m ms`** (`max(rows, cols)`), interruption `timedOut()` à chaque itération |
| Obstacles | `HashSet<Position>` | **`BitSet`** dans `CompactGridIndex` (1 bit/case) |
| Recherche | `HashMap<Position, …>` + objets `Position` | **`int[]` primitifs + `BitSet`**, zéro allocation de `Position` pendant la recherche |
| Résultat | `Set<Position>` de toutes les visitées | **`BitSet visitedBits`** (conversion paresseuse à la demande) |
| Algorithmes | BFS, A* | BFS, A*, **Bi-A\* personnalisé**, **AdaptivePathFinder** (sélection dynamique) |
| Replanification | arrêt définitif si aucun chemin | **attente active + reprise automatique** |
| Mesures | stats dans un label | **« Comparer les algorithmes »** (fenêtre externe : longueur, visités, temps, **complexité spatiale**) + **« Benchmark officiel »** (24 cas, 20 mesures) |
| Tests | 6 | **15** (dont optimalité 4 algo × 5 grilles, benchmark, timeout, adaptatif) |
| Rapport | `docs/RAPPORT_PLAN.md` vide | **`docs/RAPPORT.md`** (3 pages, chiffres réels) |
| Encodage | UTF-16LE + BOM | **UTF-8 sans BOM** partout |

---

## 4. Détail fichier par fichier

### Nouveaux fichiers

| Fichier | Rôle et justification |
|---|---|
| `src/main/java/com/miniprojet/robot/model/CompactGridIndex.java` | **Structure personnalisée** : indexation linéaire `index = row*cols + col`, obstacles en `BitSet`, fabriques `newIntArray(initial)` / `newBitSet()`, estimation mémoire `obstacleBitsBytes()` vs `estimatedHashSetBytes()`. **474 octets** pour 906 obstacles contre **≈ 72 544 octets** en `HashSet<Position>` (÷ 153). |
| `src/main/java/com/miniprojet/robot/model/GridFactory.java` | Scénarios déterministes reproductibles : `open(m)`, `demo(m)` (murs + îlots), `wallWithGap(m)` (pire cas A*), `dense(m, density)` (graine fixe). Utilisés par l'UI et le benchmark. |
| `src/main/java/com/miniprojet/robot/algorithm/IndexSearchSupport.java` | Reconstruction du chemin depuis `parent[]`, heuristique de Manhattan calculée sur les index sans objet, contrôle du budget `overBudget(startNanos, budgetMillis)`. |
| `src/main/java/com/miniprojet/robot/algorithm/BidirectionalAStarPathFinder.java` | **Algorithme personnalisé Bi-A\*** : deux A* depuis `S` et `G`, heuristiques symétriques, condition d'arrêt exacte `min(fF)+min(fB) ≥ bestCost + h(S,G)` garantissant l'optimalité. Réduit l'exploration jusqu'à **6×** par rapport à BFS. |
| `src/main/java/com/miniprojet/robot/algorithm/AdaptivePathFinder.java` | **Sélection dynamique** : BFS par défaut (coût par nœud minimal), Bi-A* si densité ≥ 18 % et distance longue, A* en régime turbulent dense (≥ 3 replanifications), **bascule BFS** en cas de dépassement de budget. Nom suffixé `Auto:…` pour la traçabilité. |
| `src/main/java/com/miniprojet/robot/algorithm/Benchmark.java` | Benchmark officiel : 6 scénarios × 4 stratégies, 3 échauffements + 20 mesures, vérification `meanMillis ≤ budget`, rapport Markdown + comparaison mémoire. Exécutable en CLI ou depuis l'UI. |
| `src/test/java/com/miniprojet/robot/GridAndBudgetTest.java` | 9 tests : `start == goal`, invariantes de `Grid`, cohérence `visitedBits`, budget 0 ms, **optimalité identique des 4 algo sur 5 grilles 60/80**, budget `m`, compacité mémoire, benchmark 24/24, bascules de l'adaptatif. |
| `docs/RAPPORT.md` | **Rapport technique de 3 pages** : problème, preuve d'optimalité du Bi-A*, justification mémoire, tableau complet des mesures, tests, limites, commandes et questions de soutenance. |
| `MODIFICATIONS.md` | Ce fichier : guide explicatif pour reprise par un collègue / OpenCode. |

### Fichiers modifiés

| Fichier | Modifications |
|---|---|
| `model/Grid.java` | Délègue le stockage à `CompactGridIndex` ; `inBounds`, `setStart`, `setGoal`, `addObstacle` valident les bornes et **libèrent S/G** si obstacle ; `obstacleIndices()` pour parcourir les bits sans allouer ; `getObstacles()` conservée en vue immuable pour les API grand public. |
| `algorithm/PathFinder.java` | `defaultBudgetMillis(Grid) = max(rows, cols)` (**m ms**) ; `find(Grid)` délègue à `find(Grid, defaultBudgetMillis(grid))` ; contrat de coupure stricte documenté. |
| `algorithm/PathResult.java` | `visitedBits` (`BitSet`) à la place de `Set<Position>` ; `timeNanos` (précision ns) + `timeMillisExact()` ; fabriques `found` / `notFound` / `timedOut` / `empty` ; `visitedCells(Grid)` paresseuse. **C'est cette optimisation qui a fait passer le benchmark de 6,2 s à 0,40 s.** |
| `algorithm/BfsPathFinder.java` | Réécrit sur `int[] parent`, `int[] queue` (FIFO), `BitSet visited`, contrôle du budget toutes les 64 itérations, cas `start == goal`. |
| `algorithm/AStarPathFinder.java` | Réécrit sur `int[] gScore`, `int[] parent`, `BitSet closed`, file de priorité de `record Node(int index, int f)` ; ignore les nœuds fermés et les entrées obsolètes ; contrôle du budget, cas `start == goal`. |
| `view/GridView.java` | Taille de cellule adaptative pour 60/80/100 ; `setVisitedBits(BitSet)` + dessin des cases visitées et des obstacles **par parcours direct des bits**, sans créer de `Set<Position>` à chaque frame ; chemin en ligne continue, marqueurs S/G/R. |
| `App.java` | Grille 60×60 par défaut + sélecteur de taille ; budget `m ms` ; gestion `timedOut()` ; `replan(boolean)` + `waitingForPath` (reprise auto) ; modes clic sécurisés ; **« Comparer les algorithmes » dans une fenêtre `Stage` dédiée** (`compareAlgorithms()`, `spaceComplexity()`, `showComparisonWindow()`), « Benchmark officiel » en tâche de fond, « Afficher cases visitées », curseur de vitesse, Pause/Reprise, moyenne mobile des temps ; `stopAnimation()` centralisé ; nettoyage sur Reset / grille aléatoire / changement de taille. |
| `README.md`, `architecture.mmd`, `ROADMAP.md`, `docs/RAPPORT_PLAN.md` | Documentation alignée sur `exiigence1.txt` : tableau de conformité, arborescence, diagramme d'architecture à jour, lien vers `docs/RAPPORT.md`. |

---

## 5. Justification algorithmique (à savoir pour la soutenance)

- **BFS** : optimal à coût uniforme, `O(V+E)`. Sur nos structures compactes, il a le **coût par nœud le plus faible** (file FIFO `int[]`, pas de tas) → choix par défaut du sélecteur.
- **A\*** : `h` = Manhattan est **admissible** (tout chemin 4-directions fait au moins `|Δr|+|Δc|` pas) et **cohérente** (`h(u) ≤ 1 + h(v)`) → optimalité conservée, moins de cases visitées. En 8-directions, il faudrait une heuristique octile.
- **Bi-A\*** (personnalisé) : deux fronts se rejoignent au centre. L'arrêt `min(fF)+min(fB) ≥ bestCost + h(S,G)` (coûts réduits) est **exact** : sans le terme `h(S,G)`, l'arrêt était prématuré (bug détecté par le test d'optimalité sur `80×80 démo`, corrigé depuis).
- **Sélection dynamique** : arbitrage mesuré entre coût par nœud (BFS) et réduction d'exploration (A*/Bi-A*), avec repli immédiat vers BFS si le budget est dépassé.
- **Replanification** : relance depuis la position courante du robot ; en cas d'inaccessibilité temporaire, la `Timeline` reste active et réessaie à chaque pas → **reprise automatique**.

---

## 6. Résultats mesurés (réels, `JDK 25`)

`.\mvnw.cmd clean test` → **15 tests, 0 échec**.
`java -cp target/classes com.miniprojet.robot.algorithm.Benchmark` → **24/24 cas dans le budget**, même longueur optimale pour les 4 stratégies.

| Scénario | m | Budget | Longueur | Visités (BFS / A* / Bi-A* / Auto) | Temps moyen « Auto » |
|---|---:|---:|---:|---|---:|
| ouverte | 60 | 60 ms | 118 | 3600 / 1502 / 1616 / 3600 | **0,353 ms** |
| démo (murs) | 60 | 60 ms | 114 | 3477 / 909 / 806 / 3477 | **0,324 ms** |
| mur + ouverture | 60 | 60 ms | 118 | 3541 / 1271 / 1918 / 3541 | **0,062 ms** |
| dense 25 % | 60 | 60 ms | 118 | 2670 / 1178 / 520 / 520 | **0,220 ms** |
| démo | 80 | 80 ms | 154 | 6237 / 1477 / 2224 / 6237 | **0,104 ms** |
| ouverte | 100 | 100 ms | 198 | 10000 / 4122 / 3492 / 10000 | **0,193 ms** |

Mémoire (60×60, 906 obstacles) : **`BitSet` = 474 octets vs `HashSet<Position>` ≈ 72 544 octets (÷ 153)**.

---

## 7. Comment tester de ton côté (et avec OpenCode)

### 7.1 Récupération du code
Les modifications sont poussées sur la branche **`islem's_modif`** du dépôt `https://github.com/samykaderr/Path-Finder` :

```powershell
git clone https://github.com/samykaderr/Path-Finder.git
cd Path-Finder
git checkout "islem's_modif"
```

### 7.2 Lancement et vérification
```powershell
# Si JAVA_HOME n'est pas défini sur Windows :
$env:JAVA_HOME = "C:\Program Files\java\jdk-25"

.\mvnw.cmd clean test          # 15 tests JUnit 5
.\mvnw.cmd javafx:run          # démo interactive (60×60 par défaut)
java -cp target/classes com.miniprojet.robot.algorithm.Benchmark
```

Dans l'interface, pour vérifier rapidement :
1. Cliquer **« Lancer le robot »** (mode Auto) → chemin + stats en < 1 ms.
2. Pendant l'animation, cliquer pour poser un obstacle sur le tracé → **replanification immédiate** ; fermer puis rouvrir le passage → **reprise automatique**.
3. Cliquer **« Comparer les algorithmes »** → une **fenêtre séparée** affiche longueur, cases visitées, temps et complexité spatiale de chaque stratégie ; **« Benchmark officiel »** → tableau complet à mettre dans le rapport.

### 7.3 Ouverture dans OpenCode
1. Ouvrir le dossier `Path-Finder` dans OpenCode.
2. Ouvrir ce fichier `MODIFICATIONS.md` (et `docs/RAPPORT.md` pour le rapport).
3. Exemples de demandes à l'assistant OpenCode :
   - « Explique-moi la condition d'arrêt du Bi-A* et pourquoi le terme `h(S,G)` est nécessaire. »
   - « Relance les tests et le benchmark et confirme que les 24 cas respectent `m` ms. »
   - « Montre-moi où se fait la sélection dynamique dans `AdaptivePathFinder`. »
   - « Vérifie que les cases visitées sont affichées sans allocation d'objets. »

---

## 8. Limites assumées
- Grille discrète, 4 directions, coûts uniformes, environnement **entièrement connu** (pas de capteurs ni d'incertitude).
- Replanification complète à chaque blocage : largement suffisante ici (< 1 ms sur 100×100), mais une méthode incrémentale (D* Lite / LPA*) serait utile pour des grilles beaucoup plus grandes ou des changements très fréquents.
- Le calcul est borné côté algorithmique ; le rendu JavaFX et l'animation sont volontairement découplés.
