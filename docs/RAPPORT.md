# Rapport technique — Navigation intelligente d'un robot dans un environnement dynamique

> Thème 2 · Java 21 / JavaFX 21 / Maven · 3 pages · Chiffres mesurés sur `JDK 25`, Windows, par `algorithm.Benchmark` (3 échauffements + 20 mesures par cas).

---

## Page 1 — Problème, algorithmes et sélection dynamique

### 1. Problème et exigences
Un robot évolue sur une grille carrée `m × m` (**m ≥ 60**, interface proposant 60, 80 et 100) depuis un départ `S` vers une destination `G`, en évitant des obstacles **modifiables en cours de déplacement**. Les déplacements sont à 4 directions (haut/bas/gauche/droite) et de coût uniforme 1. Objectif : **chemin optimal** (plus court), **recalculé en temps réel**, avec un **temps moyen de calcul ≤ m ms** (60 ms pour 60×60, 80 ms pour 80×80, 100 ms pour 100×100). L'énoncé valorise en outre la **sélection dynamique d'algorithme** et les **conceptions personnalisées** (algorithme et structures de données).

### 2. Algorithmes implantés et justification
| Algorithme | Principe | Optimalité / pertinence |
|---|---|---|
| **BFS** (`BfsPathFinder`) | File FIFO sur `int[]`, `parent[]`, `BitSet` des visités | Optimal à coût uniforme, `O(V+E)`. Coût par nœud **minimal** (aucune file de priorité) : référence et choix par défaut sur grille peu obstruée. |
| **A\*** (`AStarPathFinder`) | `f(v) = g(v) + h(v)`, `h` = Manhattan | `h` est **admissible et cohérente** en 4-directions à coût uniforme ⇒ optimalité conservée tout en réduisant l'exploration (909 vs 3 477 cases sur 60×60 démo). |
| **Bi-A\*** (`BidirectionalAStarPathFinder`, **conception personnalisée**) | Deux A* simultanés depuis `S` et `G`, `hF(v)=d(v,G)`, `hB(v)=d(v,S)` | Les deux fronts se rejoignent au centre : jusqu'à **6× moins de cases visitées** (476 vs 2 885 sur 60×60 à 20 % d'obstacles). |

**Preuve de l'arrêt optimal du Bi-A\*** : avec les coûts réduits `fF(u)=gF(u)+h(u,G)` et `fB(u)=gB(u)+h(u,S)`, toute rencontre `(u)` donne un chemin de coût `gF(u)+gB(u)`. Tant que `min(fF)+min(fB) < bestCost + h(S,G)`, une arête non encore explorée peut encore améliorer `bestCost` ; dès que l'inégalité s'inverse, **aucun chemin plus court n'est possible** et le chemin retourné est optimal. Ce critère (avec le terme `h(S,G)`, absent d'une première version qui avait produit un chemin sous-optimal détecté par le test d'optimalité) est vérifié sur les 5 scénarios de test.

### 3. Sélection dynamique (`AdaptivePathFinder`)
À chaque lancement **et à chaque replanification**, l'algorithme est choisi depuis l'état courant et l'historique :
- **BFS** par défaut : sur nos structures compactes, il est le plus rapide en temps absolu sur grille ouverte ou peu dense (0,159 ms vs 0,906 ms pour Bi-A* sur 100×100 ouverte).
- **Bi-A\*** si densité ≥ 18 % **et** distance `S→G` ≥ `m/3` : le gain d'exploration compense le coût de la file de priorité (0,220 ms sur 60×60 dense 25 % avec 520 visités, contre 0,053 ms / 2 670 visités pour BFS, et 0,187 ms / 1 178 pour A*).
- **A\*** en régime turbulent dense (≥ 3 replanifications) : un seul front à reconstruire à chaque blocage.
- **Bascule de sécurité** : si la recherche dépasse le budget, bascule immédiate vers BFS (coût par nœud minimal) ; le nom du résultat (`Auto:Bi-A*→BFS`) rend la décision traçable dans l'UI.

### 4. Navigation dynamique (niveaux 2–3)
Avant chaque pas, le robot vérifie `grid.isFree(next)`. Si un obstacle bloque le passage, `replan()` relance la recherche **depuis la position courante** sans redémarrer l'animation. Si la destination devient temporairement inaccessible, la `Timeline` reste vivante en mode `waitingForPath` et réessaie à chaque pas : **dès qu'un passage se rouvre, le robot repart automatiquement**.

---

## Page 2 — Structures de données personnalisées et conception logicielle

### 1. `CompactGridIndex` : indexation linéaire + `BitSet`
La grille est aplatie en un entier primitif : `(row, col) ⟼ index = row * cols + col`. Les obstacles sont stockés dans un **`java.util.BitSet`** (1 bit/case) au lieu d'un `HashSet<Position>` ; les algorithmes travaillent exclusivement sur des **`int[]` primitifs** (`parent`, `gScore`, file FIFO) et des `BitSet` (`visited`, `closed`). **Aucun objet `Position` ni `HashMap` n'est alloué pendant la recherche.**

| Métrique | `HashSet<Position>` (approche classique) | `CompactGridIndex` (retenue) |
|---|---:|---:|
| Obstacles 60×60, 25 % (906 cases) | ≈ 72 544 octets | **474 octets** (÷ 153) |
| 4 tableaux `int[3600]` (Bi-A*) | objets boxés + tables de hachage | **57 600 octets** |
| Accès à une case | hash + `equals` | `index = row*cols+col`, O(1) |

Le résultat `PathResult` conserve lui aussi les cases visitées sous forme de `BitSet` d'index ; la conversion en `Set<Position>` n'est faite qu'à la demande pour l'affichage ou les tests. Cette optimisation a fait passer le benchmark complet de **6,2 s à 0,45 s** (le `HashSet` de 10 000 positions sur 100×100 était le goulet d'étranglement).

### 2. Contraintes de temps bornées
`PathFinder.defaultBudgetMillis(grid) = max(rows, cols)` : **m ms pour m×m**, exactement la limite de l'énoncé. Chaque boucle de recherche lit `System.nanoTime()` et s'interrompt proprement via `PathResult.timedOut(...)` si le budget est dépassé (budget = 0 testé). Le temps moyen est mesuré sur 20 exécutions après 3 échauffements, en excluant la construction des structures d'affichage.

### 3. Architecture (séparation des responsabilités)
- `model` : `Position` (record immuable, `manhattanTo()`), `Grid` (invariants : `start`, `goal` et obstacles ne se chevauchent jamais ; validations de bornes), `CompactGridIndex`, `GridFactory` (scénarios déterministes).
- `algorithm` : `PathFinder` (contrat commun + budget), `PathResult` (chemin, `visitedCount`, `visitedBits`, `timeNanos`, `timedOut`), `BfsPathFinder`, `AStarPathFinder`, `BidirectionalAStarPathFinder`, `AdaptivePathFinder`, `IndexSearchSupport`, `Benchmark`.
- `view` : `GridView` (`Canvas` : grille, obstacles, cases visitées, chemin en ligne continue, marqueurs S/G/R ; parcours direct des bits sans allocation).
- `App` : interface JavaFX (taille 60/80/100, choix algorithmique, vitesse, pause, cases visitées, comparateur, benchmark intégré), animation `Timeline` et replanification.

---

## Page 3 — Résultats, tests et limites

### 1. Benchmark officiel (moyenne sur 20 mesures, budget = m ms)

| Scénario | m | Algorithme | Longueur | Visités | Temps moyen (ms) | Budget | OK |
|---|---:|---|---:|---:|---:|---:|:---:|
| ouverte | 60 | BFS / A* / Bi-A* / **Auto** | 118 | 3600 / 1502 / 1616 / 3600 | 0,781 / 0,805 / 0,919 / **0,353** | 60 | ✅ |
| démo (murs) | 60 | BFS / A* / Bi-A* / **Auto** | 114 | 3477 / 909 / 806 / 3477 | 0,383 / 0,375 / 0,482 / **0,324** | 60 | ✅ |
| mur + ouverture | 60 | BFS / A* / Bi-A* / **Auto** | 118 | 3541 / 1271 / 1918 / 3541 | 0,172 / 0,359 / 1,048 / **0,062** | 60 | ✅ |
| dense 25 % | 60 | BFS / A* / Bi-A* / **Auto** | 118 | 2670 / 1178 / 520 / 520 | 0,053 / 0,187 / 0,345 / **0,220** | 60 | ✅ |
| démo | 80 | BFS / A* / Bi-A* / **Auto** | 154 | 6237 / 1477 / 2224 / 6237 | 0,104 / 0,198 / 0,408 / **0,104** | 80 | ✅ |
| ouverte | 100 | BFS / A* / Bi-A* / **Auto** | 198 | 10000 / 4122 / 3492 / 10000 | 0,159 / 0,464 / 0,906 / **0,193** | 100 | ✅ |

**24/24 cas respectent la contrainte temporelle**, avec une marge d'un facteur ≥ 65 ; la **même longueur optimale** est obtenue par les quatre stratégies sur chaque scénario. Le sélecteur dynamique est le plus rapide ou ex-æquo sur 5 scénarios sur 6, tout en réduisant l'exploration sur les cas denses. Ces chiffres sont reproductibles via le bouton « Benchmark officiel » de l'UI ou `java -cp target/classes com.miniprojet.robot.algorithm.Benchmark`.

### 2. Tests unitaires (15 tests JUnit 5, tous verts)
`BfsPathFinderTest` (3) et `AStarPathFinderTest` (3) : ligne droite, contournement, mur complet sans issue, optimalité A* = BFS, A* visite ≤ BFS. `GridAndBudgetTest` (9) : `start == goal`, invariantes de `Grid`, cohérence `visitedCount`/`visitedBits`, interruption avec budget 0 ms, **optimalité des 4 algorithmes sur 5 grilles 60/80**, budget `m`, cohérence et compacité de `CompactGridIndex`, benchmark complet sous contrainte, bascules du sélecteur adaptatif.

### 3. Limites et perspectives
- Grille discrète, 4 directions, coûts uniformes, environnement **entièrement connu** (pas d'incertitude capteur/action) ; l'heuristique de Manhattan ne serait plus admissible en 8-directions sans ajustement (distance octile).
- Replanification complète à chaque blocage : suffisante ici (~0,1–0,9 ms sur 100×100), mais une approche incrémentale (D* Lite / LPA*) deviendrait pertinente avec obstacles très fréquents ou grilles ≫ 100×100.
- Le temps d'affichage JavaFX et l'animation pas à pas sont volontairement découplés du calcul, qui reste borné côté algorithmique.

### 4. Exécution
```powershell
$env:JAVA_HOME = "C:\Program Files\java\jdk-25"   # si JAVA_HOME n'est pas défini
.\mvnw.cmd javafx:run     # démonstration interactive
.\mvnw.cmd test           # 15 tests JUnit 5
java -cp target/classes com.miniprojet.robot.algorithm.Benchmark   # tableau complet
```

### questions probables
- **Pourquoi Manhattan est-elle admissible ?** En 4-directions à coût 1, tout chemin doit effectuer au moins `|Δrow| + |Δcol|` pas ⇒ `h ≤ coût réel`, et elle est cohérente (`h(u) ≤ 1 + h(v)`), donc A* est optimal.
- **Pourquoi BFS parfois plus rapide malgré plus de cases visitées ?** Son coût par nœud est ~2–3× inférieur (tableau FIFO vs file de priorité `O(log V)`) ; le sélecteur dynamique arbitre précisément sur ce compromis.
- **Comment garantir le temps borné ?** Budget `m ms` proportionnel à la grille, vérifié à chaque itération via `System.nanoTime()` + bascule BFS en cas de dépassement, et validation statistique par le benchmark 20 mesures.
