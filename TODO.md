# À faire

## Robot

- Calibrer `wheel_separation_multiplier` (rotation sur place de 360° mesurée) et régler les gains
  de la régulation de vitesse (`config/modelidar_controllers.yaml`, `urdf/ros2_control.xacro`).
- Odométrie : elle repart de zéro à chaque reconfiguration du matériel (`board_supervisor` après
  un débranchement). La conserver entre deux configurations.
- Magnétomètre : calibrer sur le robot assemblé (`ros2 run modelidar calibrate_magnetometer`,
  voir docs/developpement.md) et passer `use_mag: true` dans `config/imu_filter.yaml`.
- Recopier les offsets de calibration de l'IMU dans `config/mpu9250.yaml` et passer
  `calibrate: False`, pour ne plus dépendre d'un robot immobile au démarrage.
- `modelibot_container` et `lslidar_container` ne redémarrent pas avec le Pi (pas de `restart`).

## Réseau

- Zenoh vers l'IHM (192.168.2.2) : relier son routeur à celui du robot, comme
  `docker/compose.pc.yaml`.
- Nav2 : erreur « Lookup would require extrapolation into the future » entre `lidar` et `map`.

## Code

- `modelidar/CMakeLists.txt` : `cxx-serial` est lié en `PRIVATE` alors que l'en-tête public
  `modelidar_comms.hpp` l'inclut ; ajouter `controller_manager` aux dépendances de build.
- Fichiers launch : longueur de lignes, espaces en fin de ligne, guillemets (flake8).

## Plus tard

- Robots Wheeltec : description xacro et pilotage.
- SBUS → PWM (`docker/Dockerfile.sbus_pwm`, service `ros_sbus` en commentaire).
