# Tester la séquence de départ

Commandes pour vérifier chaque cas de la séquence de départ
(`/localization/calibrate_start`, ADR-025), des tests automatiques aux scénarios
manuels en simulation. La procédure opérateur est dans le
[README](../../README.md#séquence-de-départ).

Toutes les commandes se lancent **dans le conteneur** Lyrical, depuis
`/workspace/software/ros2_ws`, après :

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
```

## 1. Construire

Les interfaces ont changé (`InitializePose`, `CalibrateStart`,
`CALIBRATION_INCONSISTENT`) : repartir d'un workspace propre, sinon un
`install/` périmé décode les constantes de l'ancienne numérotation.

```bash
rm -rf build install log
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 2. Tests automatiques

```bash
# Logique pure, linters et types des paquets touchés.
colcon test --packages-select galileo_config galileo_hal_core galileo_hal_can \
  galileo_hal_contract_tests galileo_localization
colcon test-result --verbose

# Un fichier précis, avec la sortie pytest.
python3 -m pytest src/galileo_localization/test/test_sequence.py -q
python3 -m pytest src/galileo_hal_core/test/test_admission.py -q
python3 -m pytest src/galileo_hal_can/test/test_backend_ros.py -q
python3 -m pytest src/galileo_config/test/test_configuration.py -q

# Acceptation Gazebo de la séquence seule, les deux couleurs : pose tirée au
# hasard près du coin, goal sans placement refusé, séquence depuis le coin,
# puis relance depuis l'estimation. Sortie complète des noeuds.
python3 -m launch_testing.launch_test src/galileo_sim_bringup/test/test_start_calibration.py

# Contrat HAL (inclut InitializePose et l'accostage du bord le plus proche).
python3 -m launch_testing.launch_test src/galileo_sim_bringup/test/test_sim_contract.py

# Toute la suite, comme la CI.
colcon test && colcon test-result --verbose
```

Le test de séquence affiche l'erreur réelle à l'arrivée, par exemple
`start calibration [yellow, from the corner]: 0.0123 m / 0.0040 rad`.

## 3. Scénarios manuels en simulation

Deux shells dans **le même** conteneur (voir le README, « Ouvrir un second
shell ») :

- **terminal 1** : le bringup, qui reste ouvert ;
- **terminal 2** : les commandes ci-dessous.

Entre deux scénarios, relancer le bringup (Ctrl+C dans le terminal 1) pour
repartir d'un simulateur neuf.

Rappels : `side` 0 = jaune, 1 = bleu ; `placement` 1 = posé près du coin,
2 = garder l'estimation ; `wall` 0 = nord, 1 = sud, 2 = est, 3 = ouest.

Pour observer à tout moment ce que le robot croit :

```bash
ros2 topic echo /localization/state --once
```

### 3.1 Jaune, depuis le coin (cas nominal)

```bash
# Terminal 1
ros2 launch galileo_sim_bringup robot.launch.py gui:=true start_side:=yellow placement:=corner
```

Noter la ligne `Robot spawned at x=… y=… theta=…` : elle doit rester à ±4 cm et
±0,1 rad de (0,22 ; 0,22 ; 0). Attendre `Start calibration is READY`.

```bash
# Terminal 2
ros2 action send_goal --feedback /localization/calibrate_start \
  galileo_interfaces/action/CalibrateStart "{side: 0, placement: 1}"
```

**Attendu** :

- le feedback passe par `step` 0, puis 1 et 2 avec `wall: 1`, puis 1 et 2 avec
  `wall: 3`, puis 3 ;
- le résultat porte `code: 1` (`SUCCEEDED`) et une `pose` proche de (0,25 ; 1,0 ; 0) ;
- dans Gazebo, le robot est garé au centre de la salle du trône jaune, flèche
  vers le centre de la table.

### 3.2 Bleu, depuis le coin

```bash
# Terminal 1
ros2 launch galileo_sim_bringup robot.launch.py gui:=true start_side:=blue placement:=corner
```

```bash
# Terminal 2
ros2 action send_goal --feedback /localization/calibrate_start \
  galileo_interfaces/action/CalibrateStart "{side: 1, placement: 1}"
```

**Attendu** :

- le robot apparaît près de (2,78 ; 0,22 ; π) ;
- il accoste `wall: 1` puis `wall: 2` ;
- il se gare à (2,75 ; 1,0 ; π), avec `code: 1`.

### 3.3 Rejouer exactement la même pose d'apparition

```bash
# Terminal 1 : deux lancements successifs avec la même graine
ros2 launch galileo_sim_bringup robot.launch.py gui:=true placement:=corner placement_seed:=essai-1
```

**Attendu** : la même ligne `Robot spawned at …` à chaque lancement. Sans
`placement_seed`, la pose change à chaque lancement.

### 3.4 Relancer après un succès (`placement: 2`)

Après le scénario 3.1 ou 3.2, sans relancer le bringup :

```bash
# Terminal 2
ros2 action send_goal --feedback /localization/calibrate_start \
  galileo_interfaces/action/CalibrateStart "{side: 0, placement: 2}"
```

**Attendu** :

- pas de `step` 0 : rien n'est déclaré ;
- le robot quitte la salle du trône, ré-accoste le mur sud puis son mur, et
  revient se garer, avec `code: 1` ;
- `correction_revision` a encore augmenté.

### 3.5 Goal sans `placement` : refusé

```bash
# Terminal 2, bringup prêt
ros2 action send_goal /localization/calibrate_start \
  galileo_interfaces/action/CalibrateStart "{side: 0}"
```

**Attendu** : `Goal was rejected.` Le robot ne bouge pas.

### 3.6 Deuxième goal pendant une séquence : refusé

```bash
# Terminal 2 : lancer une séquence…
ros2 action send_goal --feedback /localization/calibrate_start \
  galileo_interfaces/action/CalibrateStart "{side: 0, placement: 1}"

# … et pendant qu'elle roule, dans un troisième shell du même conteneur :
ros2 action send_goal /localization/calibrate_start \
  galileo_interfaces/action/CalibrateStart "{side: 0, placement: 2}"
```

**Attendu** : le second goal est rejeté, et la première séquence continue
normalement.

### 3.7 Annulation

Lancer 3.1, puis faire **Ctrl+C** dans le terminal 2 pendant un accostage.

**Attendu** :

- `send_goal` annule le goal ; le résultat porte `code: 2` (`CANCELED`) ;
- le robot s'arrête ;
- une relance avec `placement: 2` repart de là où il est.

### 3.8 Arrêt d'urgence pendant la séquence

Lancer 3.1, puis, pendant un déplacement :

```bash
ros2 service call /emergency_stop galileo_interfaces/srv/EmergencyStop "{engage: true}"
```

**Attendu** : la séquence se termine en `code: 5` (`ESTOPPED`) et le robot
s'arrête. Réarmer, puis relancer depuis l'estimation :

```bash
ros2 service call /emergency_stop galileo_interfaces/srv/EmergencyStop "{engage: false}"
ros2 action send_goal --feedback /localization/calibrate_start \
  galileo_interfaces/action/CalibrateStart "{side: 0, placement: 2}"
```

**Attendu** : la relance termine en `code: 1`.

### 3.9 Robot posé trop loin : contact incohérent rejeté

On déplace le robot **avant** de lancer la séquence : la pose déclarée
(0,22 ; 0,22) est alors fausse de 12 cm en y. C'est la même situation qu'un
arrêt sur un PAMI ou une pierre avant le mur.

```bash
# Terminal 1
ros2 launch galileo_sim_bringup robot.launch.py gui:=true placement:=corner placement_seed:=essai-1
```

```bash
# Terminal 2 : téléporter le robot 12 cm plus au nord que la pose nominale.
gz service -s /world/table/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
  --timeout 2000 --req 'name: "galileo" position: {x: 0.25 y: 0.37 z: 0.0} orientation: {w: 1.0}'

ros2 action send_goal --feedback /localization/calibrate_start \
  galileo_interfaces/action/CalibrateStart "{side: 0, placement: 1}"
```

**Attendu** :

- l'accostage sud se termine sur le mur, mais la correction (~12 cm) dépasse
  l'enveloppe déclarée ;
- le résultat porte `code: 16` (`CALIBRATION_INCONSISTENT`), avec un `detail`
  de la forme `SOUTH contact moved the estimate by 0.1xx m, beyond its …` ;
- le robot reste contre le mur sud.

Reposer le robot près du coin, puis relancer avec `placement: 1` :

```bash
gz service -s /world/table/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
  --timeout 2000 --req 'name: "galileo" position: {x: 0.25 y: 0.25 z: 0.0} orientation: {w: 1.0}'
ros2 action send_goal --feedback /localization/calibrate_start \
  galileo_interfaces/action/CalibrateStart "{side: 0, placement: 1}"
```

**Attendu** : `code: 1`.

> Un obstacle plus proche du mur que l'enveloppe déclarée (±4 cm plus la
> croissance d'erreur) est indiscernable du mur pour un accostage sans capteur :
> il est accepté. Seul un écart supérieur à ce que la pose à la main peut
> expliquer est rejeté.

### 3.10 Robot posé beaucoup trop loin : aucun contact

```bash
# Terminal 2, bringup neuf lancé avec placement:=corner
gz service -s /world/table/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
  --timeout 2000 --req 'name: "galileo" position: {x: 0.25 y: 0.68 z: 0.0} orientation: {w: 1.0}'
ros2 action send_goal --feedback /localization/calibrate_start \
  galileo_interfaces/action/CalibrateStart "{side: 0, placement: 1}"
```

**Attendu** :

- le robot parcourt tout son budget d'accostage (distance crue + 0,20 m) sans
  toucher le mur sud ;
- le résultat porte `code: 9` (`NO_CONTACT`) et aucune correction n'est
  appliquée.

### 3.11 Robot déplacé à la main après un succès

Après un succès (3.1), remettre le robot près du coin, puis relancer en
déclarant le coin :

```bash
gz service -s /world/table/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
  --timeout 2000 --req 'name: "galileo" position: {x: 0.20 y: 0.24 z: 0.0} orientation: {w: 1.0}'
ros2 action send_goal --feedback /localization/calibrate_start \
  galileo_interfaces/action/CalibrateStart "{side: 0, placement: 1}"
```

**Attendu** : `code: 1`, garé au centre de la salle du trône.

> En simulation, la téléportation est vue par l'odométrie : le HAL suit le saut
> au lieu de se perdre, contrairement à un vrai robot soulevé. Ce scénario
> vérifie donc surtout que `placement: 1` recale correctement. Il ne montre pas
> ce que `placement: 2` ferait d'un robot réellement perdu.

## 4. Récapitulatif des codes attendus

| Scénario | `code` attendu |
|---|---|
| 3.1, 3.2, 3.4, 3.11 | 1 `SUCCEEDED` |
| 3.5, 3.6 (second goal) | goal rejeté |
| 3.7 | 2 `CANCELED` |
| 3.8 | 5 `ESTOPPED`, puis 1 après relance |
| 3.9 | 16 `CALIBRATION_INCONSISTENT`, puis 1 après repose |
| 3.10 | 9 `NO_CONTACT` |
