# Modelibot

Robot à 4 roues (châssis Wild Thumper) piloté par ROS 2 Jazzy, dans des conteneurs Docker sur
un Raspberry Pi. Une carte STM32 (firmware Rust, `modelidar/firmware`) commande les moteurs et
renvoie la vitesse et la position des roues par une liaison série.

## Organisation

| Répertoire | Contenu |
| --- | --- |
| [modelidar/](modelidar/) | Paquet ROS du robot : URDF, ros2_control (`hardware/`), contrôleurs, twist_mux, lancements, règles udev |
| [modelidar/firmware/](modelidar/firmware/) | Firmware de la carte moteurs (sous-module, [README](modelidar/firmware/README.md)) |
| [mpu9250_ROS2_driver/](mpu9250_ROS2_driver/) | Driver de l'IMU MPU9250 en I2C (sous-module) |
| [Lslidar_ROS2_driver/](Lslidar_ROS2_driver/) | Driver du lidar LSLIDAR M10P/N10P (sous-module, utilisable seul) |
| [send_udp/](send_udp/) | Envoi de la position GPS en UDP vers l'IHM |
| [docker/](docker/) | Image ROS, `compose.yaml` (conteneurs du robot), `compose.pc.yaml` (PC) |
| [.devcontainer/](.devcontainer/) | Conteneur de développement VS Code (`station` de `docker/compose.pc.yaml`) |
| [docs/](docs/) | [Installation du robot](docs/installation.md), [développement](docs/developpement.md), [cartographie et navigation](docs/navigation.md), [boîtiers GPS « perdrix »](docs/perdrix.md) |

Après un clone, récupérer les sous-modules :

```sh
git submodule update --init --recursive
```

## Conteneurs

Tous les conteneurs sont en réseau `host` et communiquent avec **Zenoh** (`rmw_zenoh_cpp`) par le
routeur `zenoh_router` (port 7447).

| Service | Rôle | Démarrage |
| --- | --- | --- |
| `zenoh_router` | Routeur Zenoh, un par machine | toujours |
| `modelibot_container` | ros2_control, description du robot, twist_mux, RViz (`modelidar.launch.py`) | toujours |
| `imu_container` | IMU MPU9250 : `/imu/data_raw`, `/imu/mag` | toujours |
| `imu_filter_container` | Orientation de l'IMU (filtre de Madgwick) : `/imu/data` | toujours |
| `lslidar_container` | Lidar : `/scan` | toujours |
| `camera_container` | Caméra MIPI (libcamera) : `/camera/image_raw`, `/camera/image_raw/compressed` | toujours |
| `web_video_container` | Flux MJPEG de la caméra pour les pages web (port 8080) | toujours |
| `web_container` | Page web du robot (port 8000) : carte, waypoints, caméra, arrêt | toujours |
| `rosbridge_container` | Websocket rosbridge (port 9090) pour les interfaces web | toujours |
| `nav_container` | SLAM (slam_toolbox), Nav2, exploration, waypoints (`navigation.launch.py`, `_NAV_ARGS`) | `--profile nav` |
| `gpsd_server_container` | gpsd, RTK, envoi UDP | `--profile gps` |

```sh
cp docker/env.example docker/.env      # à adapter : utilisateur, groupe i2c...
docker compose -f docker/compose.yaml up -d --build                 # robot
docker compose -f docker/compose.yaml --profile gps up -d --build   # robot + GPS
docker compose -f docker/compose.yaml logs -f imu_container         # logs d'un service
```

`--build` est nécessaire après une modification des sources ou des sous-modules : sans lui,
`up` réutilise l'ancienne image.

### Sur le PC

[docker/compose.pc.yaml](docker/compose.pc.yaml) : ROS 2 sur un PC, relié au robot (RViz,
téléopération...). Voir [docs/developpement.md](docs/developpement.md#station-pc).

```sh
docker compose -f docker/compose.pc.yaml up -d --build    # _ROBOT_IP dans docker/.env
docker exec -it modelibot_pc-station-1 bash
```

### Lidar seul

Pour tester le lidar sur un autre robot, son dépôt a son propre compose :

```sh
cd Lslidar_ROS2_driver
docker compose up -d                    # avec le routeur Zenoh déjà présent sur la machine
docker compose --profile router up -d   # avec son propre routeur Zenoh
```

Pour un robot en DDS, mettre `_RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` (par exemple) dans
`Lslidar_ROS2_driver/.env`.

## Commander le robot

Les commandes de vitesse passent par `twist_mux` ([config/twist-mux.yaml](modelidar/config/twist-mux.yaml)),
par priorité croissante :

| Source | Topic |
| --- | --- |
| Navigation, autres outils | `/cmd_vel` |
| Clavier | `/keyboard_teleop/cmd_vel` |
| Manette | `/joy_teleop/cmd_vel` |

Arrêt d'urgence :

```sh
ros2 topic pub --once /e_stop std_msgs/msg/Bool "data: true"    # arrête le robot
ros2 topic pub --once /e_stop std_msgs/msg/Bool "data: false"   # rend la main
```

Les messages sont des `TwistStamped`. La téléopération est décrite dans
[docs/developpement.md](docs/developpement.md#téléopération).

## Documentation

- [docs/installation.md](docs/installation.md) : préparer le Raspberry Pi du robot.
- [docs/developpement.md](docs/developpement.md) : conteneur de dev, compilation, simulation,
  téléopération, navigation, dépannage.
- [docs/navigation.md](docs/navigation.md) : cartographie automatique, waypoints (RViz, rosbridge).
- [docs/perdrix.md](docs/perdrix.md) : boîtiers GPS + LoRa « perdrix ».
- [modelidar/firmware/README.md](modelidar/firmware/README.md) : carte moteurs, protocole série,
  régulation.
- [TODO.md](TODO.md) : reste à faire.
