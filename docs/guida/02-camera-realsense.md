# 2. Camera RealSense D456: immagini, profondità e calibrazione

[← 1. Ollama](01-ollama.md) · [indice](README.md) · [3. SAM 3 →](03-sam3.md)

## A cosa serve

La D456 dà a ogni cattura tre cose: **immagine a colori**, **profondità allineata al colore** (stessi pixel) e **`CameraInfo`**
(intrinseche). Con la **calibrazione mano-occhio** la pipeline sa dove si trova la camera rispetto alla base del KUKA, e quindi può
portare i pixel della maschera in punti 3D nel frame del robot.

## Dove gira e come si collega

| Tratto | Protocollo | Dettagli |
|---|---|---|
| Camera → PC | **USB 3** (UVC) | serve un collegamento **USB 3.2**: con USB 2.1 la profondità non parte o è molto limitata |
| PC → container (solo Windows + WSL) | **TCP** `localhost:50551`, fotogrammi grezzi | `scripts/realsense_bridge.py`: circa 620 MB/s disponibili, 15 fotogrammi/s, ritardo misurato 15–18 ms |
| Driver → pipeline | **ROS 2** (DDS), QoS "sensor data" | topic `/camera/color/image_raw` (`bgr8`), `/camera/aligned_depth_to_color/image_raw` (`16UC1` in mm), `/camera/color/camera_info`; frame `camera_color_optical_frame` |

Le immagini sono messaggi grandi: `robot_env.sh` carica il profilo Fast DDS del kit, con memoria condivisa e messaggi fino a 16 MB.

**Due strade, a seconda del PC.**

| PC | Chi legge la camera | Perché |
|---|---|---|
| Portatile **Windows + WSL** | il **Python di Windows** (venv o conda con `pyrealsense2`), poi il ponte verso il container | RealSense non supporta WSL2: passata alla WSL con `usbipd`, la camera veniva vista ma **non mandava fotogrammi**. Su Windows i driver sono nativi |
| PC **Ubuntu** del laboratorio | il driver ROS 2 `realsense2_camera` (`ros2 launch realsense2_camera rs_launch.py camera_namespace:=/ align_depth.enable:=true`: senza `camera_namespace:=/` i topic finiscono sotto `/camera/camera/` e la pipeline non li trova) | Linux è supportato direttamente; il container deve vedere la USB |

In entrambi i casi i topic sono gli stessi e la pipeline non cambia. **La camera la usa un solo programma alla volta**: ponte,
RealSense Viewer, `realsense2_camera` e `usbipd attach` si escludono a vicenda.

## File e varianti

| File | Dove si lancia | Funzione | Varianti e opzioni (predefinito) |
|---|---|---|---|
| `scripts/check_connections.py camera` | WSL (o container) | **collegamento**: Windows vede la camera? chi la possiede (Windows, WSL, nessuno)? velocità USB in Linux, ponte attivo | `--probe` apre la camera e misura i fotogrammi (circa 15 s) |
| `scripts/realsense_probe.py` | dove la camera ha i driver: `bash scripts/rs_windows.sh scripts/realsense_probe.py` | modello, firmware, **tipo di USB**, fotogrammi al secondo di colore, profondità ed entrambi | `--reset` riavvia la camera prima della prova · `--seconds S` (**4**) |
| `scripts/rs_windows.sh` | WSL | lancia uno script del progetto col Python di Windows, nella cartella del progetto | trova da solo il venv `%USERPROFILE%\.venvs\realsense` o il conda `realsense`; `RS_WIN_PYTHON=…` per un'altra posizione; `-m pip install -r requirements-calibration.txt` installa i pacchetti |
| `scripts/realsense_bridge.py` | `send` su Windows (via `rs_windows.sh`), `ros` nel container | ponte dal vivo: Windows legge colore + profondità allineata e li manda; il container li pubblica come un driver | `send`: `--color 640x480@15` (**640x480@15**; `1280x720@15` con USB 3) · `--host` · `--port` (**50551**). `ros`: `--frame-id` · `--color-topic` · `--depth-topic` · `--camera-info-topic` · `--bind` (**0.0.0.0**) |
| `scripts/realsense_record.py` | Windows via `rs_windows.sh` | registra un file `.db3` (colore + profondità) con anteprima | `--seconds N` (conto alla rovescia, poi N s) · senza: `R` registra/pausa, `Q` chiude · `--no-depth` · `--color` / `--depth LxA@fps` · `--out` |
| `scripts/bag_export.py` | container o Windows | da un `.db3`: `color.mp4`, coppie colore/profondità PNG, intrinseche di fabbrica | `--every N` (**10**) · `--max-frames` · `--out` |
| `third_party/iiwa_d456_calibration/` | container (con `source env.sh` del toolkit) | **procedura ufficiale** di calibrazione del laboratorio: controllo della camera, intrinseche, mano-occhio, verifica | `bash handeye_oneclick.sh` (procedura guidata, una persona, AUT) · `scripts/handeye_collect.py --aut` · `scripts/handeye_solve.py DIR [--square-mm 21.45] [--install]` · `scripts/handeye_verify.py --aut` · `scripts/square_scan.py DIR`. Guida: [TUTORIAL.md](../../third_party/iiwa_d456_calibration/TUTORIAL.md) |
| `scripts/import_lab_calibration.py` | ovunque (non serve ROS) | porta il risultato del laboratorio (`handeye.json` / `handeye_current.json` + `verify.json`) nei file della pipeline | `--handeye FILE` · `--verify FILE` · `--image-size` (**1280x720**) · `--out-dir` (**`data/calibration`**) · `--force` |
| `config/calibration/lab_cell_20261203.json` | — | la calibrazione **in uso**: cella del laboratorio, 3 dicembre 2026 (GOOD) | trascritta dal TUTORIAL; da sostituire con il file originale del laboratorio quando disponibile |
| `scripts/calibrate_camera.py` | Windows via `rs_windows.sh` (o Linux) | **alternativa**: intrinseche misurate con una scacchiera (la procedura ufficiale usa quelle di fabbrica) | `--realsense` (o `--video FILE`, `--device`) · `--pattern 4x6` (angoli **interni**) · `--square-mm 21.45` · `--size` · `--fps` · `--out` (**`data/calibration/camera_intrinsics.yaml`**) |
| `scripts/calibrate_hand_eye.py` | container, con driver del robot e camera attivi | **alternativa** alla procedura del laboratorio: mano-occhio con pose spostate a mano | `collect --pattern 4x6 --square-mm 21.45 --output FILE.jsonl` · `--camera-root-frame` (**`camera_link`**; con il ponte **`camera_color_optical_frame`**). `solve --samples A.jsonl --verify-samples B.jsonl` |
| `scripts/check_camera.sh` | container, dopo `source scripts/robot_env.sh` | topic, frequenza, un fotogramma RGB-D, confronto con la calibrazione | opzioni di `python3 -m pipeline.real.checks --help` (`--duration`, `--intrinsics-yaml`, `--handeye-yaml`) |
| `scripts/check_calibration.sh` | container | file di calibrazione presenti, completi, di buona qualità e coerenti | come sopra |
| `requirements-calibration.txt` | Windows | pacchetti del Python di Windows: `pyrealsense2==2.59.2.11152`, OpenCV 4.x con finestre, numpy, PyYAML | — |
| [docs/realsense.md](../realsense.md) | — | guida tecnica completa della camera | — |

## Parametri scelti e perché

| Parametro | Valore | Perché |
|---|---|---|
| Risoluzione del ponte | **640x480 a 15 fps** | SAM 3 gira sulla CPU e la nuvola resta piccola; funziona anche con USB 2. Con USB 3 si può salire a 1280x720@15 |
| Profondità | **allineata al colore**, `16UC1` in mm | la pipeline vuole profondità e colore negli stessi pixel; i millimetri interi sono il formato nativo della D456 |
| Frame | `camera_color_optical_frame` | la pipeline vuole il frame **ottico** (x destra, y basso, z avanti), non `camera_link` |
| Istante dei messaggi del ponte | arrivo nel container | colore e profondità arrivano insieme (scarto zero) e la TF della flangia si legge con l'orologio di ROS |
| Versioni | **2.59.2** ovunque (SDK, `pyrealsense2`, `ros-humble-librealsense2`) | le registrazioni `.db3` si leggono uguali su Windows e nel container |
| Formato delle registrazioni | `.db3` (rosbag2) | da librealsense 2.59 non esiste più il `.bag` di ROS 1 |
| Scacchiera | quella **del laboratorio**: 5×7 quadrati = **4×6 angoli interni**, lato **21,45 mm** (`config/board_chessboard_5x7_21mm.json` del toolkit) | disegnata da 21 mm ma stampata il 2 % più grande: con 21 mm l'errore di riproiezione raddoppiava (0,62 contro 0,29 px) e la profondità risultava sbagliata di 14 mm. Trovata dal robot stesso (`square_scan.py`), poi controllata col righello |
| Pose della mano-occhio | circa **18** pianificate dal toolkit (con controllo che il braccio non copra la scacchiera) + **5–6 nuove** per la verifica | la verifica su pose mai viste è l'unica prova che la calibrazione non si adatti solo ai propri dati. Soglie del progetto: centro della scacchiera mediana ≤ 3 mm, massimo ≤ 6 mm |

### La calibrazione in uso e come rifarla

La procedura **ufficiale** è quella del toolkit del laboratorio (`third_party/iiwa_d456_calibration`, importato dal repository
`jackysqing-max/iiwa-d456-calibration` @ `0e15a65`). Il suo risultato si porta nella pipeline col convertitore:

```bash
python3 scripts/import_lab_calibration.py --handeye config/calibration/lab_cell_20261203.json      # calibrazione in uso (3/12)
python3 scripts/import_lab_calibration.py --handeye <toolkit>/results/handeye_<ora>/solve_<ora>/handeye.json \
        --verify <toolkit>/results/handeye_<ora>/verify_<ora>/verify.json --force                  # dopo una nuova calibrazione
bash scripts/check_calibration.sh
```

Il convertitore scrive `data/calibration/camera_intrinsics.yaml` e `handeye_result.yaml` e stampa i due comandi della TF statica:
`publish_tf_command` (`lbr_link_0 → camera_link`, con `realsense2_camera`, che aggiunge da sé `camera_link → frame ottico`) e
`publish_tf_command_optical` (`lbr_link_0 → camera_color_optical_frame`, col ponte da Windows, che non pubblica `camera_link`).
La calibrazione è marcata "verificata" solo se la verifica del laboratorio è GOOD ed entro le soglie del progetto; altrimenti la
pipeline la rifiuta.

**Dove si lancia il toolkit.**
- **Portatile Ubuntu del laboratorio:** la procedura guidata `handeye_oneclick.sh` è fatta per quello. Apre le finestre con
  `gnome-terminal`, usa il dominio ROS predefinito e il kit installato in `~/medrob_students`.
- **Nel nostro container:** quegli elementi non ci sono, quindi si usano gli script passo per passo del
  [TUTORIAL](../../third_party/iiwa_d456_calibration/TUTORIAL.md) (`camera_check.py`, `board_view.py`, `handeye_collect.py`,
  `handeye_solve.py`, `handeye_verify.py`), dopo:

```bash
source scripts/robot_env.sh                              # lbr-stack del progetto (LBR_WS) e dominio ROS 30, come il driver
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
pretende un flusso **rettificato**: con il ponte a 640x480 o con `realsense2_camera` non rettificato si ferma. È il punto ancora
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
python3 scripts/check_connections.py camera --probe                      # WSL: collegamento e fotogrammi veri
bash scripts/rs_windows.sh scripts/realsense_probe.py                    # WSL: solo la diagnosi della camera
python3 scripts/realsense_bridge.py ros                                  # container (terminale dedicato)
bash scripts/rs_windows.sh scripts/realsense_bridge.py send              # WSL (terminale dedicato)
bash scripts/check_camera.sh                                             # container: topic, fotogramma, calibrazione
```

## Problemi visti e rimedi

| Sintomo | Causa | Rimedio |
|---|---|---|
| Viewer o probe: `2.1` accanto al nome, "Depth stream start failure" | cavo o porta USB 2 | cavo originale, porta USB 3 (blu, "SS" o USB-C), niente hub |
| "No Frames Received" anche solo col colore | collegamento USB difettoso, camera in uno stato strano dopo passaggi a WSL | scollegare e ricollegare; `realsense_probe.py --reset`; un'altra porta |
| la camera non compare né in Windows né in WSL | vincolata con `usbipd bind --force` e non collegata | `usbipd unbind --busid <id>` da amministratore (`check_connections.py camera` lo segnala) |
| nessun fotogramma dal ponte | Viewer aperto, oppure camera passata alla WSL | chiudere il Viewer; `usbipd detach` |
| il preflight dice `the rectified CameraInfo does not match the intrinsics YAML` | il ponte pubblica le intrinseche **di fabbrica** e il colore **non rettificato**; non legge `camera_intrinsics.yaml` | limite noto del ponte (vedi Stato): per la geometria calibrata serve un flusso rettificato con la calibrazione misurata |
| `collect` salta gli scatti per "TF assente" | driver del robot non in `COMMANDING_ACTIVE` (in T1 consenso rilasciato) o frame radice sbagliato | tenere consenso e Start; con il ponte `--camera-root-frame camera_color_optical_frame` |

## Stato

- Ponte, diagnosi, registrazione, esportazione e calibrazione intrinseca: provati su dati sintetici e sulla registrazione del
  laboratorio; il ponte fino a `preflight` e `capture` della pipeline.
- 16 dicembre 2026, in laboratorio: D456 su USB 3.2, ponte a 15 fotogrammi/s, `check_camera.sh` con colore, profondità (76%
  valida) e CameraInfo OK. Se la camera si scollega il mittente ora **aspetta che torni e riparte da solo** (prima usciva con
  un errore); il ricevitore vede una nuova connessione. Nel container il ponte vuole `--ipc host` come il driver: con 64 MB di
  `/dev/shm` passava solo il `CameraInfo`.
- Calibrazione del laboratorio del 3/12 importata (`scripts/import_lab_calibration.py`): accettata dal caricatore della pipeline e
  da `check_calibration.sh` (tutto OK); il comando della TF per `camera_link` coincide con quello del laboratorio. Test in
  `tests/test_import_lab_calibration.py`.
- **Da fare:** il flusso dal vivo deve corrispondere alla calibrazione: colore 1280×720 **rettificato** con la profondità allineata
  e un `CameraInfo` coerente. Né il ponte (640x480, intrinseche di fabbrica, nessuna rettifica) né `realsense2_camera` così
  com'è lo forniscono: finché manca, la pipeline calibrata dal vivo si ferma al controllo di coerenza. Le strade possibili sono
  rettificare il flusso (per esempio con `image_proc`) oppure far correggere la distorsione alla pipeline, come fa il toolkit
  del laboratorio: è una scelta da fare.
