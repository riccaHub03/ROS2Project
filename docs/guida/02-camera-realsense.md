# 2. Camera RealSense D456: immagini, profondità e calibrazione

[← 1. Ollama](01-ollama.md) · [indice](README.md) · [3. SAM 3 →](03-sam3.md)

## A cosa serve

La D456 dà a ogni cattura tre cose: **immagine a colori**, **profondità allineata al colore** (stessi pixel) e **`CameraInfo`**
(intrinseche). Con la **calibrazione mano-occhio** la pipeline sa dove si trova la camera rispetto alla base del KUKA, e quindi può
portare i pixel della maschera in punti 3D nel frame del robot.

## Dove gira e come si collega

| Tratto | Protocollo | Dettagli |
|---|---|---|
| Camera → PC → container | **USB 3** (UVC) | serve un collegamento **USB 3.2**: con USB 2.1 la profondità non parte o è molto limitata. Il container vede `/dev` del PC (`docker_shell.sh`) |
| Driver → pipeline | **ROS 2** (DDS), QoS "sensor data" | topic `/camera/color/image_raw` (`rgb8` o `bgr8`), `/camera/aligned_depth_to_color/image_raw` (`16UC1` in mm), `/camera/color/camera_info`; frame `camera_color_optical_frame` |

Le immagini sono messaggi grandi: `robot_env.sh` carica il profilo Fast DDS del kit, con memoria condivisa e messaggi fino a 16 MB.

La camera la legge il driver ROS 2 `realsense2_camera`, nel container:

```bash
ros2 launch realsense2_camera rs_launch.py camera_namespace:=/ align_depth.enable:=true \
    rgb_camera.color_profile:=1280x720x15 depth_module.depth_profile:=848x480x15
```

Senza `camera_namespace:=/` i topic finiscono sotto `/camera/camera/` e la pipeline non li trova. 1280x720 è la risoluzione della
calibrazione. **La camera la usa un solo programma alla volta**: `realsense2_camera`, RealSense Viewer, `realsense_probe.py` e
`realsense_record.py` si escludono a vicenda.

## File e varianti

| File | Dove si lancia | Funzione | Varianti e opzioni (predefinito) |
|---|---|---|---|
| `scripts/pc/check_connections.py camera` | PC (o container) | **collegamento**: il PC vede la camera? a che velocità USB? | `--probe` apre la camera e misura i fotogrammi (circa 15 s) |
| `scripts/container/realsense_probe.py` | container, con `realsense2_camera` spento | modello, firmware, **tipo di USB**, fotogrammi al secondo di colore, profondità ed entrambi | `--reset` riavvia la camera prima della prova · `--seconds S` (**4**) |
| `scripts/container/realsense_record.py` | container, con `realsense2_camera` spento | registra un file `.db3` (colore + profondità) con anteprima | `--seconds N` (conto alla rovescia, poi N s) · senza: `R` registra/pausa, `Q` chiude · `--no-depth` · `--color` / `--depth LxA@fps` · `--out` |
| `scripts/container/bag_export.py` | container | da un `.db3`: `color.mp4`, coppie colore/profondità PNG, intrinseche di fabbrica | `--every N` (**10**) · `--max-frames` · `--out` |
| `third_party/iiwa_d456_calibration/` | container (con `source env.sh` del toolkit) | **procedura ufficiale** di calibrazione del laboratorio: controllo della camera, intrinseche, mano-occhio, verifica | `bash handeye_oneclick.sh` (procedura guidata, una persona, AUT) · `scripts/handeye_collect.py --aut` · `scripts/handeye_solve.py DIR [--square-mm 21.45] [--install]` · `scripts/handeye_verify.py --aut` · `scripts/square_scan.py DIR`. Guida: [TUTORIAL.md](../../third_party/iiwa_d456_calibration/TUTORIAL.md) |
| `scripts/container/import_lab_calibration.py` | ovunque (non serve ROS) | porta il risultato del laboratorio (`handeye.json` / `handeye_current.json` + `verify.json`) nei file della pipeline | `--handeye FILE` · `--verify FILE` · `--image-size` (**1280x720**) · `--out-dir` (**`data/calibration`**) · `--force` |
| `config/calibration/lab_cell_20261203.json` | — | la calibrazione **in uso**: cella del laboratorio, 3 dicembre 2026 (GOOD) | trascritta dal TUTORIAL; da sostituire con il file originale del laboratorio quando disponibile |
| `scripts/container/calibrate_camera.py` | container | **alternativa**: intrinseche misurate con una scacchiera (la procedura ufficiale usa quelle di fabbrica) | `--realsense` (o `--video FILE`, `--device`) · `--pattern 4x6` (angoli **interni**) · `--square-mm 21.45` · `--size` · `--fps` · `--out` (**`data/calibration/camera_intrinsics.yaml`**) |
| `scripts/container/calibrate_hand_eye.py` | container, con driver del robot e camera attivi | **alternativa** alla procedura del laboratorio: mano-occhio con pose spostate a mano | `collect --pattern 4x6 --square-mm 21.45 --output FILE.jsonl` · `--camera-root-frame` (**`camera_link`**). `solve --samples A.jsonl --verify-samples B.jsonl` |
| `scripts/container/check_camera.sh` | container, dopo `source scripts/container/robot_env.sh` | topic, frequenza, un fotogramma RGB-D, confronto con la calibrazione | opzioni di `python3 -m pipeline.real.checks --help` (`--duration`, `--intrinsics-yaml`, `--handeye-yaml`) |
| `scripts/container/check_calibration.sh` | container | file di calibrazione presenti, completi, di buona qualità e coerenti | come sopra |

## Parametri scelti e perché

| Parametro | Valore | Perché |
|---|---|---|
| Risoluzione | colore **1280x720 a 15 fps**, profondità 848x480 allineata al colore | è la risoluzione della calibrazione; 15 fps bastano a una presa da ferma e tengono basso il traffico USB |
| Profondità | **allineata al colore**, `16UC1` in mm | la pipeline vuole profondità e colore negli stessi pixel; i millimetri interi sono il formato nativo della D456 |
| Frame | `camera_color_optical_frame` | la pipeline vuole il frame **ottico** (x destra, y basso, z avanti), non `camera_link` |
| Versioni | **2.59.2** (`pyrealsense2`, `ros-humble-librealsense2`) | le registrazioni `.db3` del RealSense Viewer 2.59 si leggono uguali nel container |
| Formato delle registrazioni | `.db3` (rosbag2) | da librealsense 2.59 non esiste più il `.bag` di ROS 1 |
| Scacchiera | quella **del laboratorio**: 5×7 quadrati = **4×6 angoli interni**, lato **21,45 mm** (`config/board_chessboard_5x7_21mm.json` del toolkit) | disegnata da 21 mm ma stampata il 2 % più grande: con 21 mm l'errore di riproiezione raddoppiava (0,62 contro 0,29 px) e la profondità risultava sbagliata di 14 mm. Trovata dal robot stesso (`square_scan.py`), poi controllata col righello |
| Pose della mano-occhio | circa **18** pianificate dal toolkit (con controllo che il braccio non copra la scacchiera) + **5–6 nuove** per la verifica | la verifica su pose mai viste è l'unica prova che la calibrazione non si adatti solo ai propri dati. Soglie del progetto: centro della scacchiera mediana ≤ 3 mm, massimo ≤ 6 mm |

### La calibrazione in uso e come rifarla

La procedura **ufficiale** è quella del toolkit del laboratorio (`third_party/iiwa_d456_calibration`, importato dal repository
`jackysqing-max/iiwa-d456-calibration` @ `0e15a65`). Il suo risultato si porta nella pipeline col convertitore:

```bash
python3 scripts/container/import_lab_calibration.py --handeye config/calibration/lab_cell_20261203.json      # calibrazione in uso (3/12)
python3 scripts/container/import_lab_calibration.py --handeye <toolkit>/results/handeye_<ora>/solve_<ora>/handeye.json \
        --verify <toolkit>/results/handeye_<ora>/verify_<ora>/verify.json --force                  # dopo una nuova calibrazione
bash scripts/container/check_calibration.sh
```

Il convertitore scrive `data/calibration/camera_intrinsics.yaml` e `handeye_result.yaml` e stampa il comando della TF statica da
lasciare acceso: `publish_tf_command` (`lbr_link_0 → camera_link`; `realsense2_camera` aggiunge da sé `camera_link → frame ottico`).
La calibrazione è marcata "verificata" solo se la verifica del laboratorio è GOOD ed entro le soglie del progetto; altrimenti la
pipeline la rifiuta.

**Dove si lancia il toolkit.**
- **Fuori dal container, sul PC:** la procedura guidata `handeye_oneclick.sh` è fatta per un PC Ubuntu con il kit installato. Apre le finestre con
  `gnome-terminal`, usa il dominio ROS predefinito e il kit installato in `~/medrob_students`.
- **Nel nostro container:** quegli elementi non ci sono, quindi si usano gli script passo per passo del
  [TUTORIAL](../../third_party/iiwa_d456_calibration/TUTORIAL.md) (`camera_check.py`, `board_view.py`, `handeye_collect.py`,
  `handeye_solve.py`, `handeye_verify.py`), dopo:

```bash
source scripts/container/robot_env.sh                              # lbr-stack del progetto (LBR_WS) e dominio ROS 30, come il driver
source third_party/iiwa_d456_calibration/env.sh          # usa lo stesso LBR_WS; profilo DDS per le immagini grandi
cd third_party/iiwa_d456_calibration
```

Driver, camera e script di calibrazione devono stare nello **stesso** `ROS_DOMAIN_ID`. I risultati finiscono in
`third_party/iiwa_d456_calibration/results/` (le immagini restano fuori da git, i JSON si possono versionare come registro).

**Calibrazione del 3 dicembre 2026** (GOOD, robot in AUT): camera a x 0,053, y 0,516, z 0,690 m da `lbr_link_0`, inclinata di
15,5°; 17 pose su 18, 0,29 px, leave-one-out mediana 0,46 mm; verifica su 5 pose nuove mediana 0,50 mm, massimo 1,82 mm; la
profondità della D456 legge circa **+4,4 mm** a 0,4–0,5 m. Vale **finché la camera resta dov'era**: se viene spostata o toccata,
si rifà la mano-occhio. Non serve rifarla se si smonta la scacchiera o si cambia risoluzione o preset di profondità.

**Attenzione alla risoluzione e alla distorsione.** La calibrazione usa il colore **grezzo a 1280×720** con le intrinseche di
fabbrica (distorsione non nulla). Il controllo dal vivo della pipeline confronta `CameraInfo` e risoluzione con questi file e
pretende un flusso **rettificato**: con `realsense2_camera` non rettificato si ferma. È il punto ancora
aperto (vedi Stato).

### La mano-occhio e le modalità del robot

`collect` legge la TF base → flangia **nell'istante della foto**. Il driver del KUKA la pubblica solo con la sessione FRI in
`COMMANDING_ACTIVE`, quindi:

- **T1**: a ogni scatto LBRServer deve essere attivo con **consenso e Start premuti**. Fra uno scatto e l'altro il braccio si sposta
  o con la finestra cartesiana del kit (via FRI; in T1 vuole ancora consenso e Start), o fermando LBRServer, muovendo il braccio
  dalla smartPAD e ripartendo **prima col driver (Ctrl-C e di nuovo `ros2 launch …`) e poi con LBRServer**. Riavviare solo
  LBRServer contro il driver vecchio dà "Timeout before FRI connection quality reached GOOD or EXCELLENT". In pratica servono due persone;
- **AUT**: LBRServer resta attivo senza tenere nulla e il braccio si sposta con la finestra cartesiana (chiede conferma). Nessuno
  vicino al braccio, arresto di emergenza a portata di mano.

Vedi la tabella completa in [4. KUKA](04-kuka.md#modalità-t1-t2-aut).

## Verifica

```bash
python3 scripts/pc/check_connections.py camera                              # PC: la camera e' su USB 3?
python3 scripts/container/realsense_probe.py                                       # container, driver spento: fotogrammi veri
ros2 launch realsense2_camera rs_launch.py camera_namespace:=/ align_depth.enable:=true \
    rgb_camera.color_profile:=1280x720x15 depth_module.depth_profile:=848x480x15    # container (terminale dedicato)
bash scripts/container/check_camera.sh                                             # container: topic, fotogramma, calibrazione
```

## Problemi visti e rimedi

| Sintomo | Causa | Rimedio |
|---|---|---|
| Viewer o probe: `2.1` accanto al nome, "Depth stream start failure" | cavo o porta USB 2 | cavo originale, porta USB 3 (blu, "SS" o USB-C), niente hub |
| "No Frames Received" anche solo col colore | collegamento USB difettoso o camera in uno stato strano | scollegare e ricollegare; `realsense_probe.py --reset`; un'altra porta |
| `lsusb` la vede ma il container no | container creato prima di `-v /dev:/dev` | `docker rm surgical_ros2`, poi `bash scripts/pc/docker_shell.sh` |
| `realsense2_camera`: "device busy" | Viewer, probe o registrazione ancora aperti | chiuderli (un solo programma alla volta) |
| il preflight dice `the rectified CameraInfo does not match the intrinsics YAML` | `realsense2_camera` pubblica il colore **non rettificato** con la sua distorsione | limite noto (vedi Stato): serve un flusso rettificato |
| `collect` salta gli scatti per "TF assente" | driver del robot non in `COMMANDING_ACTIVE` (in T1 consenso rilasciato) o frame radice sbagliato | tenere consenso e Start; `--camera-root-frame camera_link` con `realsense2_camera` |

## Stato

- Diagnosi, registrazione, esportazione e calibrazione intrinseca: provati su dati sintetici e sulla registrazione del laboratorio.
- `realsense2_camera` nel container: il nodo `/camera` parte con `camera_namespace:=/`; **non ancora provato con la camera
  collegata a un PC Ubuntu** (le prove dal vivo del 16/12 sono state fatte sul portatile Windows, branch `windows-wsl`).
- Calibrazione del laboratorio del 3/12 importata (`scripts/container/import_lab_calibration.py`): accettata dal caricatore della pipeline e
  da `check_calibration.sh` (tutto OK); il comando della TF per `camera_link` coincide con quello del laboratorio. Test in
  `tests/test_import_lab_calibration.py`.
- **Da fare:** il flusso dal vivo deve corrispondere alla calibrazione: colore 1280×720 **rettificato** con la profondità allineata
  e un `CameraInfo` coerente. `realsense2_camera` così com'è non lo fornisce: finché manca, la pipeline calibrata dal vivo si ferma al controllo di coerenza. Le strade possibili sono
  rettificare il flusso (per esempio con `image_proc`) oppure far correggere la distorsione alla pipeline, come fa il toolkit
  del laboratorio: è una scelta da fare.
