# Installation du robot (Raspberry Pi)

## Système

Raspberry Pi OS 64 bits (ou Ubuntu), utilisateur avec le même nom que `_ROS_USER` de
`docker/.env` (par défaut `theseus`).

### Alimentation

Le Pi doit recevoir 5,1 V sans chute : 3 A pour un Pi 4, 5 A pour un Pi 5. Une alimentation trop
faible fait baisser la fréquence du processeur (tout devient environ 3 fois plus lent) et rend
l'USB et l'I2C instables. À vérifier robot en marche :

```sh
vcgencmd get_throttled    # doit afficher throttled=0x0
```

Bit 0 (`0x1`) : tension trop basse en ce moment. Bit 16 (`0x10000`) : c'est arrivé depuis le
démarrage. Causes habituelles : régulateur 5 V de 2 ou 3 A, câble USB-C fin, périphériques USB
alimentés par le Pi (ST-Link, lidar, manette) : les mettre sur un hub alimenté.

### Docker

Réf. : <https://docs.docker.com/engine/install/debian/>

```sh
sudo apt-get update
sudo apt-get install -y ca-certificates curl git
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/debian/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/debian \
  $(. /etc/os-release && echo "$VERSION_CODENAME") stable" | sudo tee /etc/apt/sources.list.d/docker.list > /dev/null
sudo apt-get update
sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
sudo adduser $USER docker    # puis se reconnecter
```

### Carte moteurs (udev)

La carte apparaît sous un nom fixe, `/dev/modelidar`, au lieu de `/dev/ttyACM0`, `ttyACM1`...

```sh
sudo cp modelidar/udev/99-modelidar.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/modelidar
```

### IMU (I2C)

Activer l'I2C (`sudo raspi-config` > Interface Options > I2C), puis relever le numéro du groupe
propriétaire de `/dev/i2c-1`, à mettre dans `_I2C_GID` de `docker/.env` :

```sh
getent group i2c    # i2c:x:994:... -> _I2C_GID=994
```

### Caméra (MIPI)

Caméra Module v1 (OV5647) sur le connecteur CAMERA, pilotée par libcamera (pas l'ancienne pile du
firmware). Dans `/boot/firmware/config.txt` :

```ini
#start_x=1               # ancienne pile caméra : incompatible avec libcamera
camera_auto_detect=1
```

Après redémarrage, `sudo dmesg | grep ov5647` montre le capteur et `/dev/video0` s'appelle
`unicam-image` (`cat /sys/class/video4linux/video0/name`). La règle udev ci-dessus
(`99-modelidar.rules`) donne `/dev/dma_heap/*` au groupe `video`, dont le numéro va dans
`_VIDEO_GID` de `docker/.env` :

```sh
getent group video          # video:x:44:... -> _VIDEO_GID=44
ls -l /dev/dma_heap/        # crw-rw---- root video
```

### Réseau : Wi-Fi pour l'accès, Ethernet pour le lidar

Le lidar (M10P, Ethernet) a l'adresse `192.168.1.200` et envoie ses mesures en UDP à
`192.168.1.102`, ports 2368 et 2369 (`Lslidar_ROS2_driver/lslidar_driver/params/lsx10.yaml`).
Le port Ethernet du Pi lui est réservé, avec cette adresse ; l'accès au Pi passe par le Wi-Fi.

Configurer le Wi-Fi d'abord, en restant connecté en Ethernet, et vérifier l'accès SSH par le
Wi-Fi avant de toucher à `eth0` :

```sh
nmcli dev wifi list                                   # réseaux visibles
sudo nmcli dev wifi connect "<SSID>" password "<mot de passe>"
# Réseau WPA2/WPA3 mixte qui refuse la connexion : forcer WPA2
sudo nmcli con mod "<SSID>" wifi-sec.key-mgmt wpa-psk && sudo nmcli con up "<SSID>"
```

Puis, connecté par le Wi-Fi :

```sh
sudo nmcli con mod "<connexion eth0 actuelle>" connection.autoconnect no
sudo nmcli con add type ethernet ifname eth0 con-name lidar \
     ipv4.method manual ipv4.addresses 192.168.1.102/24 ipv6.method disabled
sudo nmcli con up lidar
```

Pas de passerelle sur `lidar` : la route par défaut reste sur le Wi-Fi. Vérifier :

```sh
ping -c 3 192.168.1.200
sudo tcpdump -ni eth0 -c 5 udp port 2368
```

Sans adresse `192.168.1.102`, le driver affiche `lslidar poll() timeout, port: 2368`.

### Noyau temps réel (optionnel)

```sh
sudo addgroup realtime
sudo usermod -a -G realtime $(whoami)
sudo tee /etc/security/limits.d/rtkernel.conf > /dev/null <<EOF
@realtime soft rtprio 99
@realtime soft memlock unlimited
@realtime hard rtprio 99
@realtime hard memlock unlimited
EOF
```

## Dépôt et conteneurs

```sh
git clone --recurse-submodules -b modelibot git@github.com:cbares/Ensea-CoHoMa-III-ROS.git ~/modelidar_ws
cd ~/modelidar_ws
cp docker/env.example docker/.env    # adapter _ROS_USER, _I2C_GID, _ROS_DOMAIN_ID
docker compose -f docker/compose.yaml up -d --build
```

Tous les services du robot ont `restart: unless-stopped` : ils redémarrent avec le Pi.
`modelibot_container` démarre sans RViz (`gui:=false`) : RViz tourne sur le PC
(`docker/compose.pc.yaml`).

Mise à jour :

```sh
git pull && git submodule update --init --recursive
docker compose -f docker/compose.yaml up -d --build
```

Le build de l'image échoue si un paquet n'a pas été compilé (sous-module non récupéré, par
exemple) : relancer `git submodule update --init --recursive`.

## Vérifications

```sh
docker compose -f docker/compose.yaml ps          # aucun service en "Restarting"
docker compose -f docker/compose.yaml logs -f     # tous les logs
docker exec -it modelibot-modelibot_container-1 bash
  ros2 node list
  ros2 control list_hardware_components           # Modelidar: active
  ros2 topic hz /imu/data_raw
  ros2 topic hz /imu/data                         # orientation (filtre de Madgwick)
  ros2 topic hz /scan
```

- **IMU** : elle se calibre au démarrage, robot immobile et à plat (environ 1000 mesures).
  `Failed to open file descriptor` dans les logs : `_I2C_GID` est faux.
- **Carte moteurs** : `board_supervisor` active le matériel et les contrôleurs dès que
  `/dev/modelidar` existe, et après un débranchement.
- **Un service redémarre en boucle** (`docker inspect -f '{{.RestartCount}}' <conteneur>`) : lire
  ses logs. Un `Package '...' not found` veut dire que l'image a été construite sans ce paquet.

## Plusieurs machines (IHM, PC)

Le routeur Zenoh du robot accepte les connexions sur le port TCP 7447. Un PC s'y relie avec
[docker/compose.pc.yaml](../docker/compose.pc.yaml) et `_ROBOT_IP` : voir
[docs/developpement.md](developpement.md#station-pc).
