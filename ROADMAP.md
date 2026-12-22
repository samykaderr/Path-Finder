# Roadmap 3 jours — Thème 2 : Navigation intelligente d'un robot

> **⚠ Mise à jour selon `exiigence1.txt` :** les cibles initiales (grille 15×20/30×30, budget fixe 100 ms) ont été portées à **60×60 minimum**, budget **m ms**, **sélection dynamique** et **algorithme + structure de données personnalisés** (`CompactGridIndex`, `BidirectionalAStarPathFinder`, `AdaptivePathFinder`). Voir le rapport final dans [`docs/RAPPORT.md`](docs/RAPPORT.md) et le benchmark dans `algorithm/Benchmark.java`.

> **Thème :** 2 — Navigation intelligente d'un robot dans un environnement dynamique
> **Stack :** Java 21 + JavaFX 21 + Maven
> **Objectif visé :** Niveau 3 (13 pts N1 + 3 pts N2 + 4 pts N3 = 20/20)
> **Principe :** chaque jour se termine par une version **exécutable et démontrable**.
> Ne jamais passer au jour suivant si la checklist du jour n'est pas verte.

---

## Vue d'ensemble

| Jour | Objectif | Niveau livré | Livrable démontrable |
|------|----------|--------------|----------------------|
| **Jour 1** | Modèle grille + BFS + GUI statique | **Niveau 1 (13/20)** | Cliquer « Lancer » → le robot suit un chemin affiché en ligne jusqu'à la destination |
| **Jour 2** | Obstacles dynamiques + replanification | **Niveau 2 (+3 → 16/20)** | Ajouter/supprimer un obstacle pendant le déplacement → nouvel itinéraire en temps réel |
| **Jour 3** | A* optimal sous contrainte de temps + comparaison + rapport | **Niveau 3 (+4 → 20/20)** | BFS vs A* : même chemin optimal, A* explore moins de cases ; rapport 3 pages prêt |

**Règle d'or des 3 jours :** le Jour 3 après-midi est réservé au rapport et à la répétition de démo.
Si Jour 2 soir le N2 n'est pas stable, on abandonne les bonus du N3 et on livre N2 propre.

---

## JOUR 1 — Niveau 1 : recherche d'un chemin (obstacles fixes)

### Matin (9h–12h) — Fondations
- [ ] Créer le projet Maven + JavaFX, vérifier `mvn javafx:run` démarre une fenêtre vide
- [ ] `model/Position.java` : `record Position(int row, int col)`
- [ ] `model/Grid.java` : grille `rows × cols`, `Set<Position> obstacles`, `start`, `goal`,
      méthodes `isFree(p)`, `neighbors(p)` (4-directions : haut/bas/gauche/droite)
- [ ] `algorithm/PathResult.java` : chemin + nb cases visitées + temps (ms) + nom algo
- [ ] `algorithm/PathFinder.java` : interface `PathResult find(Grid grid)`
- [ ] `algorithm/BfsPathFinder.java` : file FIFO + dictionnaire `parent` pour reconstruire le chemin

### Après-midi (13h–17h) — GUI + test
- [ ] `view/GridView.java` : grille dessinée (Canvas ou GridPane) — robot, destination, obstacles
- [ ] Dessiner le **chemin sous forme de ligne** reliant robot → destination en contournant les obstacles
- [ ] Boutons : `Lancer` (calcul + animation pas à pas), `Reset`, grille aléatoire, vider
- [ ] Mode édition : clic = obstacle, clic droit / mode = déplacer départ/destination
- [ ] Tests unitaires : chemin vide→objectif direct, contournement d'un mur, aucun chemin (mur complet), départ = destination

### ✅ Critères de validation Jour 1
- [ ] Le programme démarre et affiche grille + robot + destination + obstacles
- [ ] BFS trouve un chemin valide, affiché en ligne continue
- [ ] Animation : le robot avance case par case jusqu'à la destination
- [ ] Si aucun chemin : message clair « Aucun chemin trouvé » (pas de crash)
- [ ] **Commit / sauvegarde** : `v0.1-niveau1`

---

## JOUR 2 — Niveau 2 : obstacles en temps réel

### Matin (9h–12h) — Dynamique
- [ ] Pendant l'animation, permettre d'ajouter/supprimer un obstacle au clic (sans arrêter le robot)
- [ ] Détection : avant chaque pas, vérifier que la case suivante du chemin est toujours libre
- [ ] Si bloqué → **replanification** depuis la position actuelle du robot (`BfsPathFinder.find(...)`)
- [ ] Bouton mode « obstacle » pour éditer pendant l'animation + ajout aléatoire automatique (timer)
- [ ] Cas piège : obstacle ajouté sur la ligne du chemin / qui ferme le passage / qui rouvre un passage

### Après-midi (13h–17h) — Robustesse + mesures
- [ ] Si plus aucun chemin : robot s'arrête, message « Destination inaccessible », reprise auto si un passage se rouvre
- [ ] Empêcher de poser un obstacle sur le robot ou la destination
- [ ] Afficher les stats à chaque (re)calcul : longueur du chemin, cases visitées, temps de calcul
- [ ] Tests : obstacle qui coupe le chemin → nouvel itinéraire ; obstacle retiré → raccourci repris
- [ ] Tester les cas limites : robot acculé, mur complet puis ouverture, grille 5×5 et 30×30

### ✅ Critères de validation Jour 2
- [ ] Un obstacle qui apparaît sur le chemin provoque un nouveau tracé **sans redémarrer** l'animation
- [ ] La ligne affichée est toujours cohérente avec les obstacles visibles
- [ ] Aucun crash si la destination devient temporairement inaccessible
- [ ] **Sauvegarde** : `v0.2-niveau2`

---

## JOUR 3 — Niveau 3 : plus court chemin sous contrainte de temps + rapport

### Matin (9h–12h) — A* et comparaison (le cœur du N3)
- [ ] `algorithm/AStarPathFinder.java` : file de priorité `f = g + h`, `h` = distance de Manhattan, `g` = coût depuis le départ
- [ ] Sélecteur d'algorithme dans l'UI : **BFS / A\*** (+ Greedy en bonus si temps)
- [ ] **Contrainte de temps bornée** : chronométrer chaque recherche (`System.nanoTime()`),
      budget cible affiché (ex. < 100 ms sur grille 30×30), interrompre proprement si dépassé
- [ ] Tableau de comparaison automatique (à mettre dans le rapport) :

  | Grille | Algo | Longueur chemin | Cases visitées | Temps (ms) |
  |--------|------|-----------------|----------------|------------|
  | 10×10 libre / mur / labyrinthe | BFS | … | … | … |
  | 10×10 … | A* | … | … | … |
  | 30×30 … | BFS / A* | … | … | … |

- [ ] Vérifier : BFS et A* donnent la **même longueur optimale** (grille non pondérée), A* visite moins de cases

### Après-midi (13h–15h) — Polish démo
- [ ] Vitesse d'animation réglable (slider), Pause/Reprise, affichage des cases visitées (optionnel, très parlant en démo)
- [ ] Replanification avec A* quand un obstacle apparaît/disparaît (N3 = N2 + optimal + borné)
- [ ] Scénarios de démo préparés : 1) labyrinthe fixe 2) obstacle dynamique qui bloque 3) comparaison BFS/A* chiffrée
- [ ] **Sauvegarde** : `v1.0-niveau3` + zip du projet testé sur une machine propre

### Fin de journée (15h–17h+) — Rapport & présentation
- [ ] Rapport technique **3 pages max** selon le plan de `docs/RAPPORT_PLAN.md` (algorithmes, structures, optimisations, tests, limites)
- [ ] PCs de secours : vidéo d'écran de la démo (30–60 s) au cas où JavaFX ne démarre pas le jour J
- [ ] Préparer les réponses aux questions probables : complexité BFS/A*, admissibilité de Manhattan, pourquoi A* est optimal ici, limites (grille discrète, 4-directions, coûts uniformes)

### ✅ Critères de validation Jour 3
- [ ] A* trouve le plus court chemin, en temps borné mesuré et affiché
- [ ] Tableau BFS vs A* rempli avec de **vrais chiffres** (temps, cases visitées, longueur)
- [ ] Rapport 3 pages + code source + instructions d'exécution (`mvn javafx:run`) prêts à remettre
- [ ] Démo répétée une fois chronomètre en main, sans crash

---

## Risques & parades

| Risque | Parade |
|--------|--------|
| JavaFX ne démarre pas (version JDK, modules) | Valider `mvn javafx:run` dès Jour 1 matin — ne pas coder 2 jours avant de tester le lancement |
| Replanification buggée en cours d'animation | La logique de replan est testée en unitaire (sans GUI) avant d'être branchée sur l'animation |
| A* prend du retard | Bonus sacrifiable : Greedy, affichage des visitées. Le minimum N3 = A* + mesure du temps + tableau comparatif |
| Rapport bâclé le dernier soir | Rédiger le rapport **en continu** : 15 min le soir de J1 et J2 (stats déjà mesurées) |
| Questions du jury | Chaque choix doit être défendable : file FIFO (BFS), file de priorité (A*), Manhattan admissible car grille 4-directions à coût uniforme |

## Choix algorithmiques à justifier en soutenance

- **BFS** : optimal en longueur sur grille non pondérée, complexité `O(V+E)` — référence simple et prouvable.
- **A\*** : même optimalité + heuristique de Manhattan **admissible** (elle ne surestime jamais le vrai coût restant en 4-directions),
  donc elle ne dégrade pas l'optimalité tout en explorant moins de cases.
- **Replanification** : à chaque blocage, on relance la recherche depuis la position courante du robot — simple, correct,
  et suffisant puisque la grille ≤ quelques centaines de cases se recalcule en < quelques ms.
- **Limites à assumer** : grille discrète, déplacements 4-directionnels, coûts uniformes, environnement connu (pas de capteurs/bruit) —
  un score/chemin optimal ici ne préjuge pas d'un robot réel sans modèle d'incertitude.
