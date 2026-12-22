# Navigation intelligente d'un robot — Mini-projet TP Algorithmique Avancée

Application JavaFX : un robot se déplace dans une grille de son départ vers une destination
en évitant des obstacles, avec **replanification en temps réel** et recherche du
**plus court chemin sous contrainte de temps** (BFS vs A*).

## Prérequis

- JDK 21+
- Maven 3.9+ **ou** le wrapper fourni (`mvnw.cmd`, aucune installation requise)

## Lancer

```powershell
.\mvnw.cmd javafx:run
```

## Tester la logique (sans GUI)

```powershell
.\mvnw.cmd test
```

## Arborescence

```
src/main/java/com/miniprojet/robot/
├── App.java                        # point d'entrée JavaFX
├── model/
│   ├── Position.java               # record (row, col)
│   └── Grid.java                   # grille, obstacles, voisins
├── algorithm/
│   ├── PathFinder.java             # interface commune
│   ├── PathResult.java             # chemin + visitées + temps
│   ├── BfsPathFinder.java          # Niveau 1
│   └── AStarPathFinder.java        # Niveau 3 (optimal, borné en temps)
└── view/
    └── GridView.java               # affichage grille + chemin + robot
src/test/java/com/miniprojet/robot/
├── BfsPathFinderTest.java
└── AStarPathFinderTest.java
docs/RAPPORT_PLAN.md                # plan du rapport 3 pages
ROADMAP.md                          # planning détaillé sur 3 jours
```

## État d'avancement

Voir `ROADMAP.md` — Jour 1 : BFS + GUI statique, Jour 2 : obstacles dynamiques,
Jour 3 : A* sous contrainte de temps + comparaison + rapport.
