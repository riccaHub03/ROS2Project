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
| PC **Ubuntu** del laboratorio | il driver ROS 2 `realsense2_camera` (`ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true`) | Linux è supportato direttamente; il container deve vedere la USB |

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
| `scripts/calibrate_camera.py` | Windows via `rs_windows.sh` (o Linux) | **intrinseche** con una scacchiera: anteprima, cattura delle pose, calcolo | `--realsense` (o `--video FILE`, `--device`) · `--pattern 4x6` (angoli **interni**) · `--square-mm 21` (lato **misurato**) · `--size` · `--fps` · `--out` (**`data/calibration/camera_intrinsics.yaml`**). Tasti: SPAZIO cattura, U annulla, C calcola, D anteprima corretta, Q esce |
| `scripts/calibrate_hand_eye.py` | container, con driver del robot e camera attivi | **mano-occhio** (camera fissa, scacchiera avvitata alla flangia) | `collect --pattern --square-mm --output FILE.jsonl` · `--color-topic` · `--base-frame` (**`lbr_link_0`**) · `--flange-frame` (**`lbr_link_ee`**) · `--camera-root-frame` (**`camera_link`**; con il ponte **`camera_color_optical_frame`**) · `--timeout` (**8 s**). `solve --samples A.jsonl --verify-samples B.jsonl --output` (**`data/calibration/handeye_result.yaml`**) |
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
| Scacchiera | quella **del laboratorio**: 4×6 angoli interni, lato misurato (21 mm nelle prove) | `--pattern` conta gli angoli interni, non i quadrati; il lato si misura con il calibro, non si copia dall'esempio |
| Pose della mano-occhio | circa **16** per il calcolo + almeno **6 nuove** per la verifica | la verifica su pose mai viste è l'unica prova che la calibrazione non si adatti solo ai propri dati. Robot **fermo** a ogni scatto, rotazioni su almeno due assi, scacchiera entro ~45° dalla prima posa |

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
- **Da fare:** il ponte non applica la calibrazione misurata (né `CameraInfo` né rettifica). Finché manca, la pipeline calibrata dal
  vivo via Windows si ferma al controllo di coerenza.
