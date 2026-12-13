# Développement

## Station PC

Sur un PC, [docker/compose.pc.yaml](../docker/compose.pc.yaml) lance ROS 2 avec les paquets du
robot, sans démarrer le robot : RViz, téléopération, rqt, Nav2...

| Service | Rôle |
| --- | --- |
| `zenoh_router` | Routeur Zenoh du PC, relié à celui du robot (`_ROBOT_IP`) |
| `station` | Shell ROS 2, sources montées ; conteneur de dev de VS Code |

Dans `docker/.env` (copie de `env.example`), mettre l'adresse du robot :

```sh
_ROBOT_IP=192.168.x.y    # ip -br addr show wlan0, sur le Pi
```

```sh
docker compose -f docker/compose.pc.yaml up -d --build
docker exec -it modelibot_pc-station-1 bash
  ros2 topic list         # topics du robot : /scan, /imu/data_raw...
```

Le routeur du PC réessaie tant que le robot n'est pas joignable : l'ordre de démarrage n'a pas
d'importance. Après un changement de `_ROBOT_IP` :
`docker compose -f docker/compose.pc.yaml up -d zenoh_router`.

Sans `_ROBOT_IP`, le PC reste seul : c'est le mode pour la simulation
(`use_mock_hardware:=true`). Ne pas lancer la simulation en étant relié au robot : ses nodes
auraient les mêmes noms et topics que ceux du robot (ou changer `_ROS_DOMAIN_ID`).

Un seul routeur Zenoh par machine (port 7447) : ne pas lancer `docker/compose.yaml` (robot) sur
le même PC.

### VS Code

Ouvrir le dépôt dans VS Code, puis « Reopen in Container » : le conteneur est `station`. Après
une modification de `docker/` : « Rebuild Container ».

Les sources sont montées dans `~/ws/src`, l'espace de travail est compilé avec
`--symlink-install` : les fichiers Python, launch, YAML et URDF modifiés sont pris en compte
sans recompiler. Le C++ doit être recompilé :

```sh
cd ~/ws
colcon build --symlink-install --packages-select modelidar
source install/setup.bash
colcon test --packages-select modelidar && colcon test-result --verbose
```

### Affichage (RViz)

`station` utilise le serveur X de l'hôte. Sous GNOME/Wayland, le cookie X est dans
`/run/user/1000/.mutter-Xwaylandauth.*` et change à chaque connexion : avant de lancer le
conteneur,

```sh
export XAUTHORITY=$(ls /run/user/1000/.mutter-Xwaylandauth.*)
```

Erreur typique sinon : `Authorization required... could not connect to display :0`.

## Lancer le robot

```sh
ros2 launch modelidar modelidar.launch.py
```

| Argument | Défaut | Rôle |
| --- | --- | --- |
| `use_mock_hardware` | `false` | Matériel simulé : les commandes sont recopiées en états, pas de carte |
| `gui` | `true` | Lance RViz |
| `device` | `/dev/modelidar` | Port série de la carte |
| `imu` | `false` | Lance aussi le driver IMU (sur le robot, il a son propre conteneur) |
| `prefix` | `""` | Préfixe des joints (plusieurs robots) |
| `log_level` | `info` | `debug` affiche chaque échange série |

Sans carte, sur un PC :

```sh
ros2 launch modelidar modelidar.launch.py use_mock_hardware:=true
```

Autres lancements :

```sh
ros2 launch modelidar view_robot.launch.py   # modèle seul, avec joint_state_publisher_gui
ros2 launch modelidar demo_launch.py         # robot qui tourne en rond (mock_state_publisher.py)
```

Vérifier l'URDF :

```sh
xacro $(ros2 pkg prefix modelidar)/share/modelidar/urdf/wild_thumper.urdf.xacro | check_urdf -
```

## Téléopération

Manette (maintenir le bouton d'activation, bouton turbo pour la pleine vitesse) :

```sh
ros2 launch modelidar teleop.launch.py joy_config:=xbox    # ou ps3, ps5, atk3...
```

Clavier (dans un terminal à part) :

```sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  --params-file $(ros2 pkg prefix modelidar)/share/modelidar/config/teleop.yaml \
  -r cmd_vel:=/keyboard_teleop/cmd_vel
```

Les vitesses de la manette sont dans [config/joystick.yaml](../modelidar/config/joystick.yaml),
les priorités dans [config/twist-mux.yaml](../modelidar/config/twist-mux.yaml).

## IMU

`/imu/data_raw` et `/imu/mag` viennent du driver MPU9250, `/imu/data` (orientation) du filtre
de Madgwick ([config/imu_filter.yaml](../modelidar/config/imu_filter.yaml)).

### Calibrer le magnétomètre

Sans calibration, le filtre n'utilise pas le magnétomètre : le cap dérive lentement. Pour un cap
absolu, mesurer le champ ajouté par le robot (moteurs, batterie), robot assemblé, à plat, loin
des masses métalliques :

```sh
ros2 run modelidar calibrate_magnetometer                       # tourner le robot à la main, 2 tours en 60 s
ros2 run modelidar calibrate_magnetometer --ros-args -p rotate_speed:=0.5   # le robot tourne seul
```

Le script affiche les lignes `mag_bias_x/y` et `use_mag: true` à recopier dans
`config/imu_filter.yaml`, puis : `docker compose -f docker/compose.yaml restart imu_filter_container`.
Il signale une couverture insuffisante (moins de 300°), des points dispersés ou un champ
anormal. Paramètres : `duration` (60 s), `rotate_speed` (rad/s, 0 = à la main).

## Lidar

```sh
ros2 topic pub --once /lslidar_order std_msgs/msg/Int8 "{data: 1}"   # démarre le lidar
ros2 topic hz /scan
```

Paramètres : `Lslidar_ROS2_driver/lslidar_driver/params/lsx10.yaml` (port série, topic, frame).

## Caméra

`camera_container` (camera_ros, libcamera) publie l'image en 640 × 480 à 15 images/s
([config/camera.yaml](../modelidar/config/camera.yaml)) :

```sh
ros2 topic hz /camera/image_raw/compressed
ros2 param list /camera                         # contrôles libcamera : ExposureTime, AeEnable...
ros2 param set /camera AeExposureMode 1         # exemple
```

- RViz : affichage **Image**, topic `/camera/image_raw`, transport `compressed` (léger en Wi-Fi).
- Page web : `http://<ip-du-pi>:8080/stream?topic=/camera/image_raw&type=ros_compressed`
  (`web_video_container`, le JPEG de la caméra sans réencodage) ; liste des flux :
  `http://<ip-du-pi>:8080/`.
- Logs au démarrage : `docker compose -f docker/compose.yaml logs camera_container`.
  `no cameras available` : voir [installation.md](installation.md#caméra-mipi).

### Calibration de la caméra

Nécessaire pour la vision (marqueurs ArUco, mesures) : focale, centre optique et distorsion de
l'objectif, publiés sur `/camera/camera_info`. Valable pour une résolution (640 × 480) : à refaire
si `width`/`height` changent dans [config/camera.yaml](../modelidar/config/camera.yaml).

1. **Damier** : imprimer par exemple le
   [motif d'OpenCV](https://github.com/opencv/opencv/blob/4.x/doc/pattern.png) (9 × 6 coins
   intérieurs), à 100 %, le coller bien à plat sur un carton. Mesurer un carré à la règle
   (l'imprimante peut changer l'échelle).
2. **Sur le PC, dans la station** (fenêtre graphique). L'image compressée traverse le Wi-Fi, puis
   est décompressée sur le PC (l'image brute ferait environ 14 Mo/s) :

   ```sh
   ros2 run image_transport republish --ros-args -p in_transport:=compressed -p out_transport:=raw \
     -r in/compressed:=/camera/image_raw/compressed -r out:=/camera_pc/image_raw &
   ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.024 --no-service-check \
     --ros-args -r image:=/camera_pc/image_raw
   ```

   `--size` : coins intérieurs (pas les carrés) ; `--square` : côté d'un carré en mètres.
3. **Montrer le damier** à la caméra : partout dans l'image (bords et coins compris), près et
   loin, incliné dans tous les sens, en le tenant immobile à chaque pose. Les barres X, Y, Size,
   Skew passent au vert ; **CALIBRATE** (une minute ou plus), vérifier que l'image affichée est
   bien redressée, puis **SAVE** : `/tmp/calibrationdata.tar.gz`.
4. **Enregistrer dans le dépôt** (toujours dans la station) :

   ```sh
   tar xzf /tmp/calibrationdata.tar.gz -C /tmp ost.yaml
   cp /tmp/ost.yaml ~/ws/src/modelidar/config/camera_info.yaml
   ```

   et dans [config/camera.yaml](../modelidar/config/camera.yaml) :

   ```yaml
       camera_info_url: file:///home/theseus/ws/src/modelidar/config/camera_info.yaml
   ```

5. Commiter, `git pull` sur le Pi, `docker compose -f docker/compose.yaml restart camera_container`.
   Vérifier : `ros2 topic echo --once /camera/camera_info --field k` (plus que des zéros), et plus
   de `Camera calibration file ... not found` dans les logs.

## Navigation (Nav2, SLAM)

Voir [navigation.md](navigation.md). Test sans robot, tout en une commande (PC seul, sans
`_ROBOT_IP`) : base simulée, lidar simulé, navigation avec exploration, rosbridge et page web.

```sh
docker compose -f docker/compose.pc.yaml --profile sim up -d
```

Page web : `http://localhost:8001` (`_SIM_WEB_PORT`). RViz depuis `station` (commande
ci-dessous). Arguments de la navigation : `_SIM_NAV_ARGS` dans `docker/.env` (par défaut
`explore:=true`). Nouvelle carte : `docker compose -f docker/compose.pc.yaml restart sim_nav`.
Arrêt : `docker compose -f docker/compose.pc.yaml stop sim_base sim_lidar sim_nav sim_rosbridge sim_web`.

À la main, dans la station :

```sh
ros2 launch modelidar modelidar.launch.py use_mock_hardware:=true gui:=false
ros2 run modelidar fake_lidar                      # /scan simulé
ros2 launch modelidar navigation.launch.py         # explore:=true pour l'exploration
rviz2 -d $(ros2 pkg prefix modelidar)/share/modelidar/urdf/navigation.rviz
```

`fake_lidar` ([fake_lidar.py](../modelidar/modelidar/fake_lidar.py)) calcule le scan d'un
appartement fictif de 8 × 6 m (trois pièces avec portes, un meuble) depuis la position du robot
simulé : la carte se construit quand le robot bouge. Le robot part de (0, 0). Un enregistrement
(`ros2 bag play`) ne convient pas : le scan rejoué ne suit pas les déplacements du robot simulé.
Sans `/scan`, slam_toolbox ne publie pas de carte.

Page web en simulation : `ros2 launch rosbridge_server rosbridge_websocket_launch.xml` et
`python3 -m http.server 8000 --directory ~/ws/src/modelidar/web`, puis `http://localhost:8000`.

### Simulation Gazebo

Gazebo (gz sim Harmonic) simule la physique, le lidar, l'IMU et la caméra, dans le même
appartement que `fake_lidar` ([worlds/appartement.sdf](../modelidar/worlds/appartement.sdf)).
Les nœuds ROS sont ceux du robot (contrôleurs, twist_mux, filtre IMU, EKF, robot_status), sur le
temps simulé (`/clock`). Image à reconstruire une fois (paquets Gazebo, PC seulement) :

```sh
docker compose -f docker/compose.pc.yaml build station
docker compose -f docker/compose.pc.yaml --profile gazebo up -d   # pas en même temps que sim
```

Fenêtre Gazebo, navigation avec exploration, rosbridge et page web (`http://localhost:8001`,
avec la caméra).
Arguments : `_GZ_ARGS` (`gui:=false`, `world:=…`, `x:=`, `y:=`, `yaw:=`) et `_SIM_NAV_ARGS`.
Arrêt : `docker compose -f docker/compose.pc.yaml stop gazebo gazebo_nav gazebo_video sim_rosbridge sim_web`.

À la main, dans la station, **au lieu du profil** (pas les deux : deux Gazebo ou deux Nav2 se
gênent, horloge qui recule, waypoints annulés) :

```sh
ros2 launch modelidar gazebo.launch.py                       # rviz:=true pour RViz
ros2 launch modelidar navigation.launch.py use_sim_time:=true explore:=true
```

Fichiers : [gazebo.launch.py](../modelidar/launch/gazebo.launch.py),
[gazebo.xacro](../modelidar/urdf/gazebo.xacro) (capteurs, `gz_ros2_control`, contact des
roues), [gz_bridge.yaml](../modelidar/config/gz_bridge.yaml) (topics Gazebo → ROS).
Particularités :

- les 4 roues du robot (skid steering) sont simulées par les deux roues virtuelles du milieu
  (différentiel) et deux billes sans frottement ; les roues visibles ne tournent pas dans
  Gazebo (DART ne gère pas les `mimic`, d'où une erreur sans conséquence au démarrage) ;
- `gui:=false` (sans fenêtre) rend les capteurs par EGL sur la première carte graphique : sur
  un PC à deux cartes dont la carte NVIDIA n'est pas utilisable dans le conteneur, le rendu
  échoue (« OpenGL 3.3 is not supported », lidar absent). Garder la fenêtre, ou ne monter que
  la carte Intel (`--device /dev/dri/card1 --device /dev/dri/renderD128` au lieu de `/dev/dri`) ;
- caméra : `/camera/image_raw` et `/camera/image_raw/compressed` (comme sur le robot) ; flux de
  la page web par `gazebo_video` (web_video_server) sur le port `_SIM_VIDEO_PORT` (8081 : 8080
  est souvent pris sur un PC), que `sim_web` donne à la page (`config.js`) ;
- si `/clock` ne parvient pas aux nœuds ROS (Gazebo tourne, mais `docker compose … logs gazebo`
  répète « No clock received ») : rien ne bouge, pas d'EKF ni de robot sur la page web.
  `docker compose -f docker/compose.pc.yaml restart gazebo gazebo_nav`. Pour l'éviter, le pont
  Gazebo → ROS ne démarre qu'une fois le robot créé dans Gazebo.

## Afficheur d'état (robot-display)

[robot-display](https://github.com/cbares/robot-display) affiche l'état du robot sur un écran
ESP32-C6. Côté modelibot, `robot_status` (lancé par `modelidar.launch.py`) publie :

- `/robot_mode` (`std_msgs/String`) : `E-STOP`, `NO BOARD` (pas de `/joint_states`),
  `EXPLORE`, `RETURN`, `WAYPOINTS`, `TELEOP` (manette ou clavier), `AUTO` (Nav2), `IDLE` ;
- `/diagnostics`, 1 Hz : `lidar` (`/scan`), `motors` (`/joint_states`), `imu`
  (`/imu/data_raw`), `camera` (`/camera/camera_info`). OK au-dessus d'une fréquence minimale,
  WARN en dessous, ERROR sans message depuis 2 s.

La batterie n'est pas mesurée (pas de capteur de tension) : pas de `/battery_state`. Paramètres
du bridge : [display_bridge.yaml](../modelidar/config/display_bridge.yaml).

```sh
ros2 launch robot_display_bridge display_bridge.launch.py \
  params:=$(ros2 pkg prefix modelidar)/share/modelidar/config/display_bridge.yaml
```

## Foxglove

```sh
sudo apt install ros-$ROS_DISTRO-foxglove-bridge
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

## Docker et ROS

Les conteneurs utilisent `network_mode: host` et `ipc: host` : les nodes de conteneurs différents
se voient comme s'ils tournaient sur l'hôte, et peuvent échanger par mémoire partagée.

Le middleware est Zenoh (`RMW_IMPLEMENTATION=rmw_zenoh_cpp`) : chaque node se connecte au routeur
`zenoh_router` (`tcp/localhost:7447`). Sans routeur, les nodes ne se voient pas. Les variables
DDS (`ROS_STATIC_PEERS`, `ROS_AUTOMATIC_DISCOVERY_RANGE`) n'ont pas d'effet avec Zenoh.

Un node C++ seul peut être lancé sans `ros2 launch` (plus rapide à démarrer, pas de processus
Python en mémoire), comme `imu_container` :

```sh
$(ros2 pkg prefix <paquet>)/lib/<paquet>/<exécutable> --ros-args -r __node:=<nom> --params-file <fichier.yaml>
```

## Créer un paquet

```sh
ros2 pkg create --build-type ament_cmake --license Apache-2.0 <nom> --dependencies rclcpp
ros2 pkg create --build-type ament_python --license Apache-2.0 <nom> --dependencies rclpy
```

Un nouveau paquet doit être ajouté au build de [docker/Dockerfile](../docker/Dockerfile)
(montage + `--packages-select`) et monté dans `docker/compose.yaml`.
