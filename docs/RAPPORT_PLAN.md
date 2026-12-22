# Plan du rapport technique — ✅ Rapport final rédigé

Le rapport complet de 3 pages avec les **vrais chiffres mesurés** se trouve dans **[RAPPORT.md](RAPPORT.md)**.

## Checklist (tous les points livrés)

- [x] **Page 1** — Problème, BFS, A* (Manhattan admissible), Bi-A* personnalisé et preuve d'optimalité, sélection dynamique, replanification + reprise auto
- [x] **Page 2** — `CompactGridIndex` (index linéaire + `BitSet` + `int[]` primitifs), justification mémoire chiffrée, budget `m ms` borné, architecture modèle / algorithme / vue
- [x] **Page 3** — Tableau du benchmark officiel (6 scénarios × 4 stratégies, 24/24 dans le budget), 15 tests JUnit verts, limites, commandes d'exécution et préparation soutenance

> Les anciens scénarios 20×20 / 15×20 / 30×30 et le budget fixe 100 ms ont été **remplacés** par les exigences de `exiigence1.txt` : grille **60×60 minimum** et budget **m ms** (60 ms pour 60×60, croissant avec la taille).
