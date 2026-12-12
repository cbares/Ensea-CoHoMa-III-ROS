# Cartographie et navigation (Nav2)

Tout tourne sur le Pi : le robot reste autonome si le Wi-Fi coupe. Le PC sert à RViz ; une
interface web peut envoyer des waypoints par rosbridge (websocket, port 9090).

```text
/scan ──► slam_toolbox ──► /map, TF map → odom
roues + IMU ──► EKF (robot_localization) ──► /odometry/filtered, TF odom → base_footprint
Nav2 : planner ─► controller (Regulated Pure Pursuit) ─► velocity_smoother ─► collision_monitor
   ─► /cmd_vel (TwistStamped) ─► twist_mux (manette et clavier prioritaires) ─► moteurs
explore (frontières) ──► NavigateToPose        waypoint_bridge (rosbridge) ──► FollowWaypoints
```

| Fichier | Rôle |
| --- | --- |
| [launch/navigation.launch.py](../modelidar/launch/navigation.launch.py) | slam_toolbox, Nav2, exploration, waypoints |
| [config/ekf.yaml](../modelidar/config/ekf.yaml) | Odométrie roues + gyroscope (lancée par `modelidar.launch.py`) |
| [config/slam_toolbox.yaml](../modelidar/config/slam_toolbox.yaml) | Cartographie |
| [config/nav2_params.yaml](../modelidar/config/nav2_params.yaml) | Nav2 : empreinte, vitesses (0,35 m/s), costmaps |
| [modelidar/explore.py](../modelidar/modelidar/explore.py) | Exploration automatique |
| [modelidar/waypoint_bridge.py](../modelidar/modelidar/waypoint_bridge.py) | Waypoints par topics (rosbridge) |

## Démarrage

La navigation est dans le profil `nav` de [docker/compose.yaml](../docker/compose.yaml)
(`nav_container`). Son mode se règle dans `docker/.env` :

```sh
_NAV_ARGS=explore:=true save_map:=/home/theseus/maps/maison      # cartographie automatique
_NAV_ARGS=                                                        # cartographie, buts à la main
_NAV_ARGS=slam_mode:=localization map:=/home/theseus/maps/maison # navigation sur une carte
```

```sh
docker compose -f docker/compose.yaml --profile nav up -d --build
docker compose -f docker/compose.yaml logs -f nav_container
```

Après un changement de `_NAV_ARGS` : `docker compose -f docker/compose.yaml --profile nav up -d nav_container`.
Le dossier [maps/](../maps/) du dépôt est monté dans le conteneur sous `~/maps`.

Sur le PC ([station](developpement.md#station-pc)) :

```sh
rviz2 -d $(ros2 pkg prefix modelidar)/share/modelidar/urdf/navigation.rviz
```

[navigation.rviz](../modelidar/urdf/navigation.rviz) reprend la vue de Nav2
(`nav2_bringup/rviz/nav2_default_view.rviz`) : carte, scan, costmaps, chemins, outils **Nav2 Goal**
et **2D Pose Estimate**, panneau **Navigation 2**. Il y ajoute la trajectoire de l'odométrie
filtrée (`/odometry/filtered`) et l'IMU (désactivée, à cocher au besoin).

## Cartographie automatique

Avec `explore:=true`, le robot va de frontière en frontière (limite entre l'espace libre connu et
l'inconnu) jusqu'à ce qu'il n'en reste plus, revient à son point de départ, puis enregistre la
carte (`save_map`) :

- `maison.posegraph` / `.data` : pour `slam_mode:=localization` ;
- `maison.pgm` / `.yaml` : image de la carte.

```sh
ros2 topic echo /explore/status                                    # exploring, returning, done
ros2 topic pub --once /explore/resume std_msgs/msg/Bool "data: false"  # pause
ros2 topic pub --once /explore/resume std_msgs/msg/Bool "data: true"   # reprise
```

Un but inaccessible est abandonné (et évité ensuite) ; un but déjà exploré en route est remplacé.
Réglages (paramètres du nœud `explore`) : `min_frontier_size` (cellules de 5 cm, 8),
`goal_timeout` (90 s), `return_home` (true).

La manette garde la priorité : la prendre en main met l'exploration en échec sur le but en
cours, qui est alors abandonné.

Carte faite à la main (sans `explore`), à enregistrer avant d'arrêter :

```sh
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/theseus/maps/maison'}"
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '/home/theseus/maps/maison'}}"
```

## Navigation par waypoints

### RViz

Avec `navigation.rviz` :

- **Nav2 Goal** (barre d'outils) : un but, le robot y va ;
- **Waypoint / Nav Through Poses Mode** (panneau Navigation 2), puis plusieurs **Nav2 Goal**,
  puis **Start Waypoint Following** : le robot les visite dans l'ordre.

En `slam_mode:=localization`, le robot doit d'abord être placé sur la carte s'il ne démarre pas
à l'endroit où elle a commencé : **2D Pose Estimate**.

### Page web du robot

`http://<ip-du-pi>:8000` (`web_container`, fichiers dans [modelidar/web/](../modelidar/web/)) :

- carte, position du robot, chemin prévu par Nav2 ; molette : zoom, glisser : déplacer ;
- **clic sur la carte** : ajoute un waypoint ; **Envoyer** : le robot les visite dans l'ordre (chaque
  point orienté vers le suivant) ; l'état de la mission s'affiche dans la liste ;
- **Effacer la carte** (après confirmation) : arrête la mission et appelle `/slam_toolbox/reset`.
  slam_toolbox repart d'une carte vierge construite à partir des scans suivants ; le robot garde
  sa position dans le repère `map`. Utile quand la carte s'est décalée. À éviter en
  `slam_mode:=localization` : la carte chargée serait perdue jusqu'au redémarrage de la navigation ;
- vitesse, état de l'exploration (pause, reprise) ;
- mode du robot (`/robot_mode`, à côté de « connecté ») et état des sous-systèmes (lidar,
  moteurs, IMU, caméra : vert, jaune si trop lent, rouge si absent), publiés par `robot_status` ;
- pilotage : source des commandes retenue par `twist_mux` (manette, clavier, navigation, aucune)
  ou « bloqué (e_stop) » ;
- diagnostics : tous les autres états publiés sur `/diagnostics` (`controller_manager`, EKF,
  Nav2, `twist_mux`…), gris après 5 s sans nouvelles ; un clic affiche leurs valeurs (fréquence
  réelle de la boucle de commande, état de la carte, temps des échanges série…) ;
- flux de la caméra ;
- **ARRÊT** : verrouille `twist_mux` (`/e_stop`), plus aucune commande ne passe, manette comprise ;
  **LIBÉRER** pour reprendre.

Elle passe par rosbridge (port 9090) et `web_video_server` (port 8080) de la machine qui la sert.
Autres adresses : `?ws=ws://<ip>:9090&video=http://<ip>:8080/stream?topic=...`. Elle fonctionne sans
Internet (roslibjs est dans `web/vendor/`).

### rosbridge (interface web)

`rosbridge_container` ouvre un websocket sur le port 9090 du Pi. Les waypoints passent par des
topics (plus simples qu'une action depuis le web) :

| Topic | Type | Rôle |
| --- | --- | --- |
| `/waypoints/goal` | `nav_msgs/Path` | Poses à visiter dans l'ordre (repère `map`) ; remplace la mission en cours |
| `/waypoints/cancel` | `std_msgs/Empty` | Arrête la mission |
| `/waypoints/status` | `std_msgs/String` | JSON : `state` (`idle`, `running`, `succeeded`, `failed`, `canceled`), `current`, `total`, `missed` |

```js
const ros = new ROSLIB.Ros({url: 'ws://<ip-du-pi>:9090'});
new ROSLIB.Topic({ros, name: '/waypoints/goal', messageType: 'nav_msgs/Path'}).publish({
  header: {frame_id: 'map'},
  poses: [
    {pose: {position: {x: 1.0, y: 0.5, z: 0}, orientation: {x: 0, y: 0, z: 0, w: 1}}},
    {pose: {position: {x: 2.0, y: -1.0, z: 0}, orientation: {x: 0, y: 0, z: 0, w: 1}}},
  ]});
new ROSLIB.Topic({ros, name: '/waypoints/status', messageType: 'std_msgs/String'})
  .subscribe(m => console.log(JSON.parse(m.data)));
```

La carte (`/map`, `nav_msgs/OccupancyGrid`) et la position du robot sur la carte (`/robot_pose`,
`geometry_msgs/PoseStamped`, 5 Hz, publiée par `robot_pose_publisher`) sont lisibles de la même façon
pour l'affichage ([web/app.js](../modelidar/web/app.js) en est un exemple).

Un waypoint inaccessible est sauté (`missed`) ; les suivants sont faits.

## Sécurité

- Vitesse limitée à 0,4 m/s et 1,5 rad/s ([nav2_params.yaml](../modelidar/config/nav2_params.yaml),
  `velocity_smoother`).
- `collision_monitor` ralentit puis arrête avant un obstacle vu par le lidar.
- `twist_mux` : la manette et le clavier passent avant Nav2 ; `/e_stop` arrête tout.

## Lidar et slam_toolbox

slam_toolbox exige le même nombre de points dans tous les scans : sinon il les rejette
(`LaserRangeScan contains 1424 range readings, expected 1422`), ne publie pas `/map`, et la
costmap globale reste à sa taille par défaut (5 × 5 m depuis le départ). Le M10P mesure un nombre
de points qui varie avec la vitesse du moteur : le driver les range dans `scan_points: 1440`
cases fixes (0,25°, `Lslidar_ROS2_driver/lslidar_driver/params/lsx10.yaml`).

## Réglages à faire sur le robot

- **Odométrie** : `wheel_separation_multiplier` (TODO) ; l'EKF prend la rotation du gyroscope,
  ce qui compense déjà une grande partie du glissement en virage.
- **Vitesse** : `desired_linear_vel` (contrôleur) et `max_velocity` (`velocity_smoother`).
- **Distance aux obstacles** : `inflation_radius` (0,45 m) des deux costmaps. Plus petit : passe
  dans les portes étroites, mais frôle les murs.
- **Pi trop chargé** (`controller_server` en retard dans les logs) : baisser
  `controller_frequency`, `update_frequency` des costmaps.

## Simulation sur le PC

La navigation se teste sans robot, avec le matériel simulé (`use_mock_hardware:=true`) et le
lidar simulé (`ros2 run modelidar fake_lidar`) : voir
[developpement.md](developpement.md#navigation-nav2-slam) (PC seul, sans `_ROBOT_IP`).
