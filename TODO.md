# À faire

## Robot

- Calibrer `wheel_separation_multiplier` (rotation sur place de 360° mesurée) et régler les gains
  de la régulation de vitesse (`config/modelidar_controllers.yaml`, `urdf/ros2_control.xacro`).
- Magnétomètre : calibrer sur le robot assemblé (`ros2 run modelidar calibrate_magnetometer`,
  voir docs/developpement.md) et passer `use_mag: true` dans `config/imu_filter.yaml`.
- Recopier les offsets de calibration de l'IMU dans `config/mpu9250.yaml` et passer
  `calibrate: False`, pour ne plus dépendre d'un robot immobile au démarrage.

## Navigation et réseau

- Fusion odométrie des roues + IMU (`robot_localization`).
- Zenoh vers l'IHM (192.168.2.2) : relier son routeur à celui du robot, comme
  `docker/compose.pc.yaml`.
- Nav2 : erreur « Lookup would require extrapolation into the future » entre `lidar` et `map`.

## Plus tard

- Robots Wheeltec : description xacro et pilotage.
- SBUS → PWM (`docker/Dockerfile.sbus_pwm`, service `ros_sbus` en commentaire).
