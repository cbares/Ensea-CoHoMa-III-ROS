# Installation du robot (Raspberry Pi)

Procédure complète pour (ré)installer le Pi du robot, dans l'ordre. Le Pi 4 démarre sur une clé
USB 3 (ou un SSD USB) ; tout ROS tourne dans Docker : le système du Pi ne fournit que le noyau,
Docker, le réseau et les droits sur les périphériques.

## Avant de réinstaller : sauvegarder

Sur une **nouvelle** clé, en gardant l'ancienne intacte (retour en arrière : la rebrancher).
Récupérer d'abord de l'ancien système :

| Quoi | Où |
| --- | --- |
| Réglages du démarrage (caméra, I2C, USB...) | `/boot/firmware/config.txt`, `/boot/firmware/cmdline.txt` |
| Réseaux Wi-Fi et connexion du lidar | `/etc/NetworkManager/system-connections/` (avec `sudo`) |
| Réglages des conteneurs | `~/modelidar_ws/docker/.env` |
| Cartes enregistrées | `~/modelidar_ws/maps/` |
| Clé SSH (accès GitHub) | `~/.ssh/` |

```sh
# sur l'ancien Pi : une archive
sudo tar czf ~/sauvegarde-pi.tgz /boot/firmware/config.txt /boot/firmware/cmdline.txt \
  /etc/NetworkManager/system-connections ~/modelidar_ws/docker/.env ~/modelidar_ws/maps ~/.ssh
sudo chown $USER ~/sauvegarde-pi.tgz
# sur le PC
scp pi@<ip-du-pi>:sauvegarde-pi.tgz .
```

L'archive contient les mots de passe Wi-Fi et la clé SSH : la garder à l'abri, ne pas la
commiter.

## Système

### Ubuntu Server sur la clé USB

Avec [Raspberry Pi Imager](https://www.raspberrypi.com/software/) sur le PC : *Raspberry Pi 4*,
*Other general-purpose OS > Ubuntu > Ubuntu Server 24.04 LTS (64-bit)*, la clé USB comme
stockage. Dans les réglages (*Edit settings*) :

- nom d'hôte (`raspberry-mobile`), utilisateur et mot de passe : le premier utilisateur a l'UID
  1000, comme celui des conteneurs (`_ROS_USER`, `theseus` par défaut) ; son nom n'a pas besoin
  d'être le même ;
- Wi-Fi (pays `FR`), pour un premier accès sans écran ;
- *Services* : SSH activé (mot de passe ou clé publique).

Brancher **une seule** clé système : avec deux clés démarrables, le Pi prend la première trouvée.
Le premier démarrage dure quelques minutes (cloud-init), puis :

```sh
ssh <utilisateur>@<ip-du-pi>      # adresse donnée par la box (raspberry-mobile.local : avahi-daemon)
sudo apt update && sudo apt full-upgrade -y && sudo reboot
```

Firmware de démarrage (EEPROM) à jour, utile au démarrage sur USB :

```sh
sudo apt install -y rpi-eeprom
sudo rpi-eeprom-update            # si une mise à jour est proposée : sudo rpi-eeprom-update -a && sudo reboot
```

Horloge : le Pi n'a pas d'horloge sauvegardée, il se met à l'heure par le réseau. Une heure fausse
casse les TF entre le Pi et le PC (`Lookup would require extrapolation into the future`) :

```sh
timedatectl                       # System clock synchronized: yes
```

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

### Réglages du démarrage (config.txt)

Dans `/boot/firmware/config.txt`, section `[all]` (comparer avec la sauvegarde de l'ancien
système) :

```ini
dtparam=i2c_arm=on        # IMU (I2C, bus 1)
camera_auto_detect=1      # caméra MIPI par libcamera
#start_x=1                # ancienne pile caméra : à laisser désactivée (incompatible libcamera)
```

Reprendre aussi les lignes ajoutées à l'ancien système (par exemple `dtoverlay=dwc2`,
`enable_uart=1`), puis `sudo reboot`.

Clé ou SSD USB très lent, ou qui se déconnecte (`dmesg` : `uas`, `reset SuperSpeed`) : certains
adaptateurs USB 3 fonctionnent mal en mode UAS. Relever son identifiant (`lsusb`, par exemple
`152d:0578`) et ajouter au début de la ligne de `/boot/firmware/cmdline.txt` (une seule ligne) :
`usb-storage.quirks=152d:0578:u`.

### Réseau : NetworkManager

Ubuntu Server gère le réseau avec netplan et systemd-networkd ; les commandes `nmcli` ci-dessous
(plusieurs Wi-Fi, connexion du lidar) demandent NetworkManager. À faire avec un accès qui ne passe
pas par le Wi-Fi (câble Ethernet sur la box, ou écran et clavier) : le Wi-Fi est coupé un
instant.

```sh
sudo apt install -y network-manager
sudo tee /etc/netplan/90-network-manager.yaml > /dev/null <<EOF
network:
  version: 2
  renderer: NetworkManager
EOF
sudo chmod 600 /etc/netplan/90-network-manager.yaml
sudo netplan apply
nmcli dev status                  # wlan0 et eth0 gérés par NetworkManager
```

Le Wi-Fi saisi dans Raspberry Pi Imager devient une connexion NetworkManager (`netplan-wlan0-...`).
Les connexions sauvegardées de l'ancien système peuvent être recopiées dans
`/etc/NetworkManager/system-connections/` (propriétaire root, droits 600), puis
`sudo nmcli con reload`. Wi-Fi et lidar : voir [Réseau](#réseau--wi-fi-pour-laccès-ethernet-pour-le-lidar).

### Docker

Réf. : <https://docs.docker.com/engine/install/ubuntu/> (le même dépôt existe pour Debian et
Raspberry Pi OS : `$ID` vaut `ubuntu` ou `debian`).

```sh
sudo apt-get update
sudo apt-get install -y ca-certificates curl git
sudo install -m 0755 -d /etc/apt/keyrings
ID=$(. /etc/os-release && echo "$ID")
sudo curl -fsSL https://download.docker.com/linux/$ID/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/$ID \
  $(. /etc/os-release && echo "$VERSION_CODENAME") stable" | sudo tee /etc/apt/sources.list.d/docker.list > /dev/null
sudo apt-get update
sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
sudo adduser $USER docker    # puis se reconnecter
docker run --rm hello-world
```

### Carte moteurs (udev)

La carte apparaît sous un nom fixe, `/dev/modelidar`, au lieu de `/dev/ttyACM0`, `ttyACM1`... La
règle ([modelidar/udev/99-modelidar.rules](../modelidar/udev/99-modelidar.rules), qui règle aussi
les droits de la caméra) s'installe après la récupération du dépôt
([Dépôt et conteneurs](#dépôt-et-conteneurs)). Vérifier, carte branchée :

```sh
ls -l /dev/modelidar
```

### IMU (I2C)

I2C activé par `dtparam=i2c_arm=on` ([config.txt](#réglages-du-démarrage-configtxt) ; Raspberry Pi
OS : `sudo raspi-config` > Interface Options > I2C). `i2c-tools` crée le groupe `i2c`, propriétaire
de `/dev/i2c-*`, dont le numéro va dans `_I2C_GID` de `docker/.env` :

```sh
sudo apt install -y i2c-tools
ls -l /dev/i2c-1            # crw-rw---- root i2c
getent group i2c            # i2c:x:994:... -> _I2C_GID=994
sudo i2cdetect -y 1         # IMU : 68 (MPU9250) et 77 (baromètre)
```

### Caméra (MIPI)

Caméra Module v1 (OV5647) sur le connecteur CAMERA (pas DISPLAY), pilotée par libcamera
(`camera_auto_detect=1`, sans `start_x=1` : voir [config.txt](#réglages-du-démarrage-configtxt)).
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

Accès GitHub : le dépôt et ses sous-modules sont en SSH (`git@github.com:...`). Clé SSH du Pi
(ou celle de la sauvegarde, dans `~/.ssh/`, droits 600) ajoutée au compte GitHub
(*Settings > SSH and GPG keys*) :

```sh
ssh-keygen -t ed25519 -C raspberry-mobile && cat ~/.ssh/id_ed25519.pub
ssh -T git@github.com       # Hi <compte>! You've successfully authenticated
```

Sans clé SSH, en HTTPS : `gh auth login` (ou un gestionnaire d'identifiants), puis
`git config --global url."https://github.com/".insteadOf git@github.com:`. Ne pas mettre de
jeton dans les URL : il se retrouve en clair dans `.git/config`.

```sh
git clone --recurse-submodules -b modelibot git@github.com:cbares/Ensea-CoHoMa-III-ROS.git ~/modelidar_ws
cd ~/modelidar_ws
cp docker/env.example docker/.env    # ou la sauvegarde
sudo cp modelidar/udev/99-modelidar.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Dans `docker/.env`, vérifier :

| Variable | Valeur |
| --- | --- |
| `_ROS_USER` | utilisateur des conteneurs (`theseus`) |
| `_I2C_GID` | `getent group i2c` |
| `_VIDEO_GID` | `getent group video` |
| `_ROS_DOMAIN_ID` | même valeur que le PC |
| `_NAV_ARGS` | mode de la navigation ([navigation.md](navigation.md)) |

Remettre les cartes sauvegardées dans `maps/`, puis construire et lancer (première fois : 30 à
45 min sur un Pi 4, dont environ 15 pour libcamera) :

```sh
docker compose -f docker/compose.yaml up -d --build
docker compose -f docker/compose.yaml --profile nav up -d    # avec la navigation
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
  ros2 topic hz /camera/image_raw/compressed      # environ 15 Hz
```

- **IMU** : elle se calibre au démarrage, robot immobile et à plat (environ 1000 mesures).
  `Failed to open file descriptor` dans les logs : `_I2C_GID` est faux.
- **Carte moteurs** : `board_supervisor` active le matériel et les contrôleurs dès que
  `/dev/modelidar` existe, et après un débranchement.
- **Caméra** : `no cameras available` : voir [Caméra](#caméra-mipi) (config.txt, `_VIDEO_GID`).
- **Un service redémarre en boucle** (`docker inspect -f '{{.RestartCount}}' <conteneur>`) : lire
  ses logs. Un `Package '...' not found` veut dire que l'image a été construite sans ce paquet.

## Plusieurs machines (IHM, PC)

Le routeur Zenoh du robot accepte les connexions sur le port TCP 7447. Un PC s'y relie avec
[docker/compose.pc.yaml](../docker/compose.pc.yaml) et `_ROBOT_IP` : voir
[docs/developpement.md](developpement.md#station-pc).
