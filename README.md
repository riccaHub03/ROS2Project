# Pick-and-place di strumenti chirurgici con il KUKA LBR iiwa 7

Una frase dell'operatore ("passami le pinze dal vassoio 2 al vassoio 1") diventa un movimento del robot reale:

```
frase ──Qwen (Ollama)──> piano
camera RealSense ──> immagine + profondità ──SAM 3──> maschera ──Qwen + regole .md──> zona di presa
                         └──calibrazione camera/mano-occhio──> nuvola di punti nel frame della base
nuvola ──GraspGen (PC con CUDA)──> prese ──PyBullet (IK, limiti, collisioni)──> percorso dei giunti validato
percorso ──MOVE da terminale──> lbr-stack FRI 1.16 ──> KUKA iiwa 7
```

> **Branch `windows-wsl`: un portatile Windows con WSL2.** Camera e Ollama su Windows, container ROS 2 nella WSL, rete del robot
> con la WSL in modalità mirrored. Per un PC con Ubuntu c'è il branch `linux-native`.

Il repository contiene **solo la pipeline reale**: la vecchia simulazione grafica, il sistema ROS 2 simulato e il controllo manuale sono
stati rimossi. PyBullet resta perché è dove si verifica il percorso (IK, collisioni) **prima** di mandarlo al robot.

> **Stato.** Ogni stadio è scritto e provato da solo: su una registrazione della RealSense del laboratorio e, per il robot, sull'hardware
> finto di lbr-stack. La catena completa con camera, robot e GraspGen veri **non è ancora stata provata**. Vedi "Cosa è verificato".

## 1. Hardware e servizi

| Cosa | Dove | Come si collega |
|---|---|---|
| KUKA LBR iiwa 7 R800, controller con **FRI 1.16** | laboratorio | Ethernet (porta X66) → PC `192.168.10.11/24`, controller `192.168.10.10`, FRI su UDP 30200. IP sulla scheda Ethernet di Windows, WSL in rete "mirrored" ([docs/robot-reale-fri.md](docs/robot-reale-fri.md)) |
| Camera Intel RealSense D456 | sopra il tavolo | USB 3 a Windows; il Python di Windows la manda al container col ponte `scripts/windows/realsense_bridge.py` ([docs/realsense.md](docs/realsense.md)) |
| Pinza Robotiq 2F-140 | flangia | **non comandata**: la pipeline si ferma e chiede all'operatore di aprirla/chiuderla |
| Ollama con Qwen 3.5 (4B o 9B) | Ollama per Windows | HTTP `127.0.0.1:11434` con la rete mirrored (`172.19.128.1:11434` con la NAT) |
| Server GraspGen | PC del collaboratore con CUDA | ZMQ `127.0.0.1:5556` via tunnel SSH ([docs/graspgen.md](docs/graspgen.md)) |
| SAM 3 | nel container (CPU) | pesi Hugging Face in cache (`scripts/container/download_sam3.py`) |

## 2. Installazione (una volta)

Passi completi, versioni e motivazione delle scelte (Docker, Humble, venv, colcon/GCC, utente, versioni fissate):
**[docs/installazione.md](docs/installazione.md)**.

```bash
git clone --recurse-submodules -b windows-wsl https://github.com/riccaHub03/ROS2Project.git && cd ROS2Project   # nella WSL
bash scripts/wsl/docker_shell.sh build            # immagine ROS 2 Humble + dipendenze, con il tuo UID (circa 8 GB)
bash scripts/wsl/docker_shell.sh                  # entra nel container (progetto in /workspace, rete della WSL)
# dentro il container:
bash scripts/container/ros2_setup.sh                    # lbr-stack FRI 1.16 in ROS2_workspace + kit medrob_iiwa_kit (10-20 min)
env -u PYTHONPATH python3 -m pipeline.prepare_assets   # URDF iiwa 7 e Robotiq 2F-140 (xacro fissato, non quello di ROS)
python3 scripts/container/download_sam3.py              # pesi SAM 3 (serve l'accesso Hugging Face)
```

Chi viene dal vecchio container (`container_ROS2_v3`): [passaggio al nuovo](docs/installazione.md#6-dal-vecchio-container-al-nuovo).

In ogni terminale della pipeline reale: `source scripts/container/robot_env.sh` (ROS 2 + lbr-stack 1.16 + kit + dominio ROS 30: driver, camera e
pipeline devono stare nello stesso dominio).

## 3. Controlli prima di ogni sessione ("ping" dell'attrezzatura)

Prima i **collegamenti fisici**, senza ROS, nella WSL: cavi, USB della camera, IP e cavo del robot, rete
WSL, firewall, ping. Con `fri-listen` (driver spento) si vede se i pacchetti FRI del controller arrivano davvero al PC.

```bash
python3 scripts/wsl/check_connections.py            # oppure: camera [--probe] | robot | fri-listen
```

Poi, nel container:

```bash
bash scripts/container/check_services.sh       # Ollama + modello, SAM 3, server GraspGen, URDF, workspace con FRI 1.16
bash scripts/container/check_calibration.sh    # YAML di calibrazione presenti, completi, di buona qualità e coerenti
bash scripts/container/check_robot.sh          # IP, ping del controller, driver, joint states, sessione FRI, modalità T1/AUT
bash scripts/container/check_camera.sh         # RealSense su USB, topic, un fotogramma RGB-D, coerenza con la calibrazione
bash scripts/container/check_all.sh            # tutti, nell'ordine
```

Ognuno stampa OK / WARN / FAIL con il comando per rimediare, scrive `data/outputs/checks_<gruppo>.json` ed esce con 1 se c'è un FAIL
(`python3 -m pipeline.real.checks --help` per le opzioni).

## 4. Una sessione, nell'ordine

1. **Robot**: rete pronta, `bash scripts/container/robot_tmux.sh` (driver + finestra del mirror) oppure solo il driver
   `ros2 launch lbr_bringup hardware.launch.py ctrl:=lbr_joint_position_command_controller model:=iiwa7`; sulla smartPAD `LBRServer`
   (10 ms, `192.168.10.11`, `POSITION_CONTROL`, `POSITION`), in **T1** con consenso e Start premuti. `bash scripts/container/check_robot.sh`.
   Prova di movimento minima del laboratorio: `python3 third_party/medrob_iiwa_kit/examples/move_demo.py --dry-run`, poi `--scale 0.3`.
2. **Camera** (resta a Windows): `python3 scripts/windows/realsense_bridge.py ros` nel container, poi
   `bash scripts/wsl/rs_windows.sh scripts/windows/realsense_bridge.py send` nella WSL. `bash scripts/container/check_camera.sh`.
3. **Calibrazione**: si usa quella del laboratorio (toolkit in `third_party/iiwa_d456_calibration`, procedura ufficiale). Quella
   in uso è del 3/12/2026 e vale finché la camera non viene spostata:
   ```bash
   python3 scripts/container/import_lab_calibration.py --handeye config/calibration/lab_cell_20261203.json   # -> data/calibration/*.yaml
   bash scripts/container/check_calibration.sh
   ```
   Il convertitore stampa il comando della TF base→camera da lasciare acceso. Per ricalibrare (camera spostata): gli script del
   toolkit nel container, passo per passo (scacchiera 5×7 da **21,45 mm** sulla flangia), poi di nuovo `import_lab_calibration.py` sul suo `handeye.json` + `verify.json`. Dettagli: [guida, camera](docs/guida/02-camera-realsense.md#la-calibrazione-in-uso-e-come-rifarla).
4. **Pipeline** (prima senza movimento, poi con):
   ```bash
   python3 run_pipeline_real.py --source ros2 --llm-model qwen3.5:9b --require-llm \
       --intrinsics-yaml data/calibration/camera_intrinsics.yaml --handeye-yaml data/calibration/handeye_result.yaml \
       --instruction "Passami le pinze emostatiche dal vassoio 2 al vassoio 1" \
       --simulate-deposit --out-dir data/outputs/prova_01
   # poi, guardati gli overlay e il video della simulazione:
   python3 run_pipeline_real.py ... --out-dir data/outputs/prova_01 --from-stage robot --execute-robot --robot-dry-run
   python3 run_pipeline_real.py ... --out-dir data/outputs/prova_01 --from-stage robot --execute-robot --robot-vmax 0.1
   ```
   Lo stadio `robot` chiede di scrivere **`MOVE`**, si ferma a ogni fase della pinza e smette di inviare al primo problema
   (sessione FRI persa, cambio di modalità, errore di inseguimento > 0,08 rad).

## 5. Gli stadi

| Stadio (`--from-stage` / `--stop-after`) | Modulo | Cosa fa | Uscita |
|---|---|---|---|
| `plan` | `pipeline/plan.py` | Qwen trasforma la frase in strumento, vassoio di partenza e di arrivo (`--require-llm`: niente ripiego) | `plan.json` |
| `capture` | `pipeline/real/capture.py`, `ros_camera.py`, `calibration.py` | un fotogramma RGB-D sincronizzato da ROS 2 (o da una clip registrata), TF della camera e della flangia, confronto con i YAML di calibrazione | `real_capture.json` |
| `segment` | `pipeline/real/segment.py` | SAM 3 con il nome dello strumento | `real_segmentation.json`, maschera, overlay |
| `refine` | `pipeline/real/refine.py` | Qwen etichetta 10 fette dello strumento (impugnatura / presa / lama) secondo `config/segmentation_rules.md`; il codice tiene la zona di presa | `real_refinement.json`, overlay ([docs/segmentation-llm.md](docs/segmentation-llm.md)) |
| `deproject` | `pipeline/real/deproject.py` | maschera + profondità → nuvola nel frame della base | `real_deprojection.json`, `.ply` |
| `grasp` | `pipeline/grasp.py`, `pipeline/graspgen/` | candidati di presa dal server GraspGen | `grasp.json` |
| `simulate` | `pipeline/real/simulation_preview.py`, `pipeline/sim/` | IK, limiti e collisioni dell'intero pick-and-place in PyBullet con iiwa 7 e Robotiq; sceglie il primo candidato fattibile | `simulation/graspgen_sim_joint_path.npz`, video |
| `robot` | `pipeline/real/fri_stream.py` | invia il percorso validato al robot via `/lbr/command/joint_position` (≤ 0,2 rad/s, conferma `MOVE`) | `real_robot_execute.json`, log CSV |
| `video` | `pipeline/real/evidence_video.py` | video delle evidenze (prompt, SAM 3, refine, prese, movimento) | `.mp4` |

Ogni stadio si lancia anche da solo (`python3 -m pipeline.real.<stadio> --help`) e scrive un report JSON in `--out-dir`.

## 6. Test

```bash
python3 -m unittest discover -s tests          # nel container; nessun dispositivo, nessuna rete
```

I test usano dati **reali** del laboratorio in `tests/fixtures/` (un frame RGB-D della RealSense, la maschera di SAM 3, un percorso dei giunti
validato) e mesh generate al volo. Coprono: piano, cattura da clip, SAM 3 (logica), refine, deproiezione, GraspGen (contro un server finto
locale), validazione del percorso in PyBullet, esecutore FRI (logica di sicurezza), controlli pre-sessione.

## 7. Cosa è verificato e cosa no

| Verificato | Non ancora |
|---|---|
| Catena su una registrazione della RealSense fino a `deproject`, con Qwen 3.5 e SAM 3 | camera dal vivo con la calibrazione |
| `refine` su pinze, forbici, bisturi (1 frame) | rete WSL2 ↔ controller KUKA |
| lbr-stack FRI 1.16 compilato nel container; `move_demo.py` e lo stadio `robot` sull'hardware finto | una sessione FRI vera, la pinza reale |
| Controlli pre-sessione eseguiti senza dispositivi (rispondono FAIL con il rimedio giusto) | GraspGen sul PC del collaboratore |

Limiti da conoscere: la validazione del percorso usa tavolo e vassoi **nominali** (`config/surgical_environment.yaml`), non la scena reale;
il montaggio della Robotiq sulla flangia non è calibrato; la prima prova va fatta in T1, lenta, con una persona sul pulsante di arresto.

## 8. Struttura

```
run_pipeline_real.py           entry point della pipeline reale
pipeline/real/                 stadi reali, camera ROS 2, calibrazione, esecutore FRI, controlli pre-sessione
pipeline/sim/                  IK, collisioni e validazione del percorso in PyBullet (usati dallo stadio simulate)
pipeline/graspgen/             client e server GraspGen
pipeline/common/               report, geometria, visione (SAM 3)
config/                        scena (surgical_environment.yaml), robot.yaml, graspgen*.yaml, regole del refine
scripts/wsl/                   nella WSL, fuori dal container: container (docker_shell.sh), collegamenti, rs_windows.sh
scripts/windows/               col Python di Windows (via rs_windows.sh): camera, ponte (realsense_bridge.py: send qui, ros nel container)
scripts/container/             nel container: setup ROS 2, ambiente robot, controlli check_*.sh, calibrazione, prove
scripts/gpu/                   sul PC con la GPU: server GraspGen
ros2/workspace.repos           lbr-stack FRI 1.16 (unico workspace ROS 2)
third_party/medrob_iiwa_kit/   kit del laboratorio (driver, mirror, move_demo) — subtree, non modificato
third_party/iiwa_d456_calibration/  calibrazione camera/mano-occhio del laboratorio — subtree, non modificato
third_party/GraspGen/          modello GraspGen ufficiale (submodule, gira sul PC con CUDA)
tests/, tests/fixtures/        test e dati reali minimi
docker/                        immagine del progetto, immagine GPU di GraspGen
```

Non versionati: `ROS2_workspace/` (compilato), `data/external/` (URDF, pesi), `data/calibration/`, `data/recordings/`, `data/outputs/`.

## Documentazione

**[Guida ufficiale (PDF)](docs/guida_ufficiale/guida_pipeline.pdf)** · [Guida del laboratorio per sezione](docs/guida/README.md) ·
[robot reale e FRI](docs/robot-reale-fri.md) · [RealSense](docs/realsense.md) · [revisione LLM](docs/segmentation-llm.md) ·
[GraspGen](docs/graspgen.md) · [validazione del moto](docs/graspgen-sim-motion.md) · [modello del robot](docs/robot-model.md) ·
[prova sulla clip](docs/pipeline-real-clip-refine-video-20261130.md) · [presentazione](docs/presentazione_pipeline_reale.md)
