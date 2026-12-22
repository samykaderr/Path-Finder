# Plan du rapport technique (3 pages maximum)

À rédiger au fur et à mesure (15 min soir de J1 et J2, finalisation J3 après-midi).
Remplir avec les **vrais chiffres** mesurés par l'application.

## Page 1 — Stratégie et algorithmes
- Problème : plus court chemin sur grille à obstacles (4-directions, coût uniforme)
- BFS : file FIFO, exploration par distance croissante, optimalité, complexité `O(V+E)`
- A* : `f = g + h`, `h` = Manhattan admissible → optimalité conservée, moins de cases explorées
- Replanification dynamique : détection du blocage + relance depuis la position courante du robot

## Page 2 — Conception et structures de données
- `Grid` / `Position` (record) / `Set<Position>` pour les obstacles (`O(1)` en recherche)
- `PathFinder` (interface) : BFS et A* interchangeables dans l'UI
- File de priorité pour A*, dictionnaire `parent` pour reconstruire le chemin
- GUI JavaFX : séparation modèle / algorithme / vue

## Page 2–3 — Optimisations et résultats des tests
- Tableau obligatoire (rempli à partir des stats affichées dans l'UI) :

  | Grille | Scénario | Algo | Longueur | Cases visitées | Temps (ms) |
  |--------|----------|------|----------|----------------|------------|
  | 20×20 | libre | BFS / A* | | | |
  | 20×20 | mur + ouverture | BFS / A* | | | |
  | 15×20 | obstacle dynamique bloquant | A* (replan) | | | |

- Tests unitaires : ligne droite, contournement, aucun chemin, A* = BFS en longueur, A* visite ≤ BFS
- Contrainte de temps : mesure `System.nanoTime()`, budget annoncé et vérifié sur grille 30×30

## Page 3 — Limites
- Grille discrète, mouvements 4-directionnels uniquement, coûts uniformes
- Environnement entièrement connu (aucune incertitude capteur/action)
- Replanification complète à chaque blocage (suffisante à cette taille, pas de D* Lite)
- Échelle : au-delà de quelques milliers de cases, une recherche incrémentale serait nécessaire

## Préparation soutenance (questions probables)
- Pourquoi Manhattan est-elle admissible ici ? Que se passerait-il en 8-directions ?
- Complexité de BFS vs A* dans le pire cas ?
- Comment garantir un temps de calcul borné ? (mesure + taille de grille limitée)
- Que fait le robot si la destination devient inaccessible, puis redevient accessible ?
