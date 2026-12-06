# À faire

## Robot

- Calibrer `wheel_separation_multiplier` (rotation sur place de 360° mesurée) et régler les gains
  de la régulation de vitesse (`config/modelidar_controllers.yaml`, `urdf/ros2_control.xacro`).
- Magnétomètre : calibrer sur le robot assemblé (`ros2 run modelidar calibrate_magnetometer`,
  voir docs/developpement.md) et passer `use_mag: true` dans `config/imu_filter.yaml`.
- Recopier les offsets de calibration de l'IMU dans `config/mpu9250.yaml` et passer
  `calibrate: False`, pour ne plus dépendre d'un robot immobile au démarrage.

## Navigation et réseau

- Nav2 sur le vrai robot : régler vitesses, `inflation_radius`, charge CPU du Pi
  ([docs/navigation.md](docs/navigation.md#réglages-à-faire-sur-le-robot)).
- Zenoh vers l'IHM (192.168.2.2) : relier son routeur à celui du robot, comme
  `docker/compose.pc.yaml`.
- Nav2 : vérifier l'erreur « Lookup would require extrapolation into the future » entre `lidar`
  et `map` (tolérances TF relevées dans `nav2_params.yaml`).

## Plus tard

- Robots Wheeltec : description xacro et pilotage.
- SBUS → PWM (`docker/Dockerfile.sbus_pwm`, service `ros_sbus` en commentaire).
