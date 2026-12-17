# Guida al laboratorio: file, comandi e scelte

Una pagina per ogni pezzo dell'attrezzatura. Ogni pagina ha sempre le stesse sezioni:
1. **a cosa serve**;
2. **dove gira e come si collega**, cioè protocollo, porta e indirizzi;
3. **file e varianti**: il dizionario dei file, con funzione e opzioni e i valori predefiniti in **grassetto**;
4. **parametri scelti e perché**;
5. **verifica**;
6. **problemi visti e rimedi**;
7. **stato**.

| # | Sezione | In una riga |
|---|---|---|
| 1 | [Ollama (Qwen)](01-ollama.md) | dalla frase al piano; revisione della maschera. HTTP, porta 11434 |
| 2 | [Camera RealSense D456](02-camera-realsense.md) | colore, profondità allineata, calibrazione intrinseca e mano-occhio. USB 3, ponte TCP 50551, ROS 2 |
| 3 | [SAM 3](03-sam3.md) | la maschera dello strumento dal suo nome. Libreria nel container, pesi locali |
| 4 | [KUKA LBR iiwa 7](04-kuka.md) | rete, FRI, **modalità T1/AUT**, driver, movimento. Ethernet X66, UDP 30200 ogni 10 ms |
| 5 | [Pinza Robotiq 2F-140](05-pinza.md) | come la conosce il software; oggi azionata a mano |
| 6 | [GraspGen](06-graspgen.md) | le prese per la 2F-140 e la loro verifica in PyBullet. ZeroMQ, porta 5556, tunnel SSH |

Installazione dell'ambiente (Docker, versioni, scelte): [docs/installazione.md](../installazione.md).

**Guida ufficiale in PDF** (tutta la pipeline, comunicazioni, nodi e topic, con schemi):
[guida_ufficiale/guida_pipeline.pdf](../guida_ufficiale/guida_pipeline.pdf). Sorgente LaTeX accanto; si ricompila con
`conda run -n latex-env tectonic docs/guida_ufficiale/guida_pipeline.tex` (ambiente conda `latex-env` con Tectonic).
Approfondimenti tecnici: [robot reale e FRI](../robot-reale-fri.md) · [RealSense](../realsense.md) ·
[revisione LLM](../segmentation-llm.md) · [GraspGen](../graspgen.md) · [kit del laboratorio](../../third_party/medrob_iiwa_kit/README.md).

## Dove si lancia (legenda usata in tutte le pagine)

| Sigla | Dove | Come ci si arriva |
|---|---|---|
| **Windows** | PowerShell o app di Windows | — |
| **WSL** | terminale Linux del portatile Windows | si apre "Ubuntu" / `wsl`; vede anche Windows (`powershell.exe`, `usbipd.exe`) |
| **host** | il PC Ubuntu del laboratorio, fuori dal container | terminale normale |
| **container** | il container ROS 2 del progetto (`/workspace`) | `bash scripts/docker_shell.sh`; per il robot e la camera **in ogni terminale** `source scripts/robot_env.sh` |
| **PC GPU** | il PC con la scheda NVIDIA che ospita GraspGen | SSH |
| **smartPAD** | il pannello del KUKA | — |

## Una sessione, terminale per terminale

Prima i **collegamenti** (livello 0, senza ROS), poi i **servizi** e il **robot**, poi i **controlli ROS 2** (livello 1), solo alla
fine la pipeline.

| # | Dove | Comando | Pagina |
|---|---|---|---|
| 0 | WSL o host | `python3 scripts/check_connections.py`: camera USB, cavo e IP del robot, rete WSL, firewall, ping | [2](02-camera-realsense.md), [4](04-kuka.md) |
| 1 | host / Windows | `bash scripts/run_ollama.sh` (o Ollama per Windows), terminale dedicato | [1](01-ollama.md) |
| 2 | PC GPU (+ tunnel) | `docker start ros2project-graspgen`; da un altro PC `ssh -N -L 5556:127.0.0.1:5556 …` | [6](06-graspgen.md) |
| 3 | container | driver: `ros2 launch lbr_bringup hardware.launch.py ctrl:=lbr_joint_position_command_controller model:=iiwa7` (o `bash scripts/robot_tmux.sh`) | [4](04-kuka.md) |
| 4 | smartPAD | LBRServer: 10 ms, 192.168.10.11, POSITION_CONTROL, POSITION; **T1**: consenso + Start tenuti; **AUT**: Start | [4](04-kuka.md#modalità-t1-t2-aut) |
| 5 | WSL + container | camera: `python3 scripts/realsense_bridge.py ros` (container) e `bash scripts/rs_windows.sh scripts/realsense_bridge.py send` (WSL); su Ubuntu `ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true` | [2](02-camera-realsense.md) |
| 6 | container | TF della calibrazione, terminale dedicato: `publish_tf_command` di `data/calibration/handeye_result.yaml` con `realsense2_camera`, `publish_tf_command_optical` col ponte (file creati da `scripts/import_lab_calibration.py`) | [2](02-camera-realsense.md#la-calibrazione-in-uso-e-come-rifarla) |
| 7 | container | `bash scripts/check_all.sh --llm-model qwen3.5:4b` (servizi, calibrazione, robot, camera) | tutte |
| 8 | container | la pipeline (sotto) | tutte |

Se il robot si ferma o LBRServer si chiude: **Ctrl-C sul driver, driver di nuovo, poi LBRServer** (passi 3 → 4).

### Il comando della pipeline, opzione per opzione

```bash
calib_args=(
  --source ros2 --world-frame lbr_link_0                                    # 2. camera dal vivo; base del robot come riferimento
  --intrinsics-yaml data/calibration/camera_intrinsics.yaml                 # 2. intrinseche misurate
  --handeye-yaml data/calibration/handeye_result.yaml                       # 2. mano-occhio verificata
)
python3 -m pipeline.real.preflight "${calib_args[@]}"                      # controllo prima della prova, non muove nulla

run_args=(
  --llm-model qwen3.5:4b --llm-timeout 90 --require-llm                     # 1. Qwen per piano e revisione
  --sam3-model data/external/sam3-prepared                                  # 3. pesi di SAM 3 dalla cartella del progetto
  --instruction "Passami le forbici dal vassoio 2 al vassoio 1"             # 1. la frase dell'operatore
  --grasp-backend graspgen --stop-after grasp                               # 6. prese da GraspGen, poi si ferma (robot fermo)
  --out-dir "data/outputs/lab_$(date +%Y%m%d_%H%M%S)"                       # una cartella nuova per ogni prova
)
python3 run_pipeline_real.py "${calib_args[@]}" "${run_args[@]}"
```

(I commenti stanno dentro gli array apposta: in bash un `# commento` dopo una `\` di fine riga spezza il comando.)

Per arrivare al movimento: `--simulate-deposit` (6, percorso completo in PyBullet), poi sulla stessa `--out-dir`
`--from-stage robot --execute-robot --robot-dry-run` e infine `--robot-vmax 0.1` (4). In AUT serve in più `--robot-aut`.

## T1 e AUT in breve

Il driver pubblica giunti e TF della flangia **solo con la sessione FRI attiva**. In **T1** è attiva solo finché **consenso e Start
sono premuti**, quindi anche i programmi che leggono e basta (controlli, mano-occhio, cattura) vogliono i tasti premuti. In **AUT**
la sessione resta attiva da sola, e i programmi che **muovono** il robot chiedono un consenso esplicito:
- `--robot-aut` per la pipeline;
- `--aut` per `fri_stream` e `move_demo.py`;
- una conferma nella finestra cartesiana.

Tabella completa per ogni programma: [4. KUKA](04-kuka.md#modalità-t1-t2-aut).

## Dizionario dei file

| File | Sezione | Funzione |
|---|---|---|
| `run_pipeline_real.py` | tutte | la pipeline reale; opzioni divise per sezione (1 LLM, 2 sorgente e calibrazione, 3 SAM 3, 4 robot, 6 GraspGen e simulazione) |
| `python3 -m pipeline.real.preflight` | tutte | controllo prima della prova sulla stessa configurazione della pipeline |
| `scripts/check_connections.py` / `.sh` | 2, 4 | **collegamenti fisici** senza ROS: camera USB, cavo/IP/rete/firewall del robot, ascolto dei pacchetti FRI (`fri-listen`) |
| `scripts/check_all.sh` | tutte | i quattro controlli ROS 2 nell'ordine |
| `scripts/check_services.sh` | 1, 3, 6 | Ollama e modello, pesi SAM 3, server GraspGen, URDF, workspace FRI 1.16 |
| `scripts/check_calibration.sh` | 2 | file di calibrazione presenti, completi, buoni e coerenti |
| `scripts/check_robot.sh` | 4 | IP, ping, versione FRI, porta 30200, giunti, sessione, modalità |
| `scripts/check_camera.sh` | 2 | topic della camera, un fotogramma RGB-D, confronto con la calibrazione |
| `scripts/run_ollama.sh` | 1 | Ollama del progetto su 127.0.0.1:11434 |
| `pipeline/plan.py` | 1 | stadio `plan` |
| `pipeline/real/refine.py`, `config/segmentation_rules.md` | 1, 3 | stadio `refine` e le sue regole |
| `scripts/realsense_probe.py` | 2 | diagnosi della camera (USB, fotogrammi al secondo) |
| `scripts/rs_windows.sh` | 2 | lancia gli script col Python di Windows da WSL |
| `scripts/realsense_bridge.py` | 2 | ponte dal vivo Windows → container |
| `scripts/realsense_record.py`, `scripts/bag_export.py` | 2 | registrazioni `.db3` e loro esportazione |
| `scripts/calibrate_camera.py` | 2 | intrinseche con la scacchiera |
| `third_party/iiwa_d456_calibration/` | 2, 4 | **procedura ufficiale** di calibrazione del laboratorio (procedura guidata, raccolta, calcolo, verifica) |
| `scripts/import_lab_calibration.py`, `config/calibration/lab_cell_20261203.json` | 2 | risultato del laboratorio → file della pipeline; calibrazione in uso (3/12) |
| `scripts/calibrate_hand_eye.py` | 2, 4 | alternativa: mano-occhio del progetto (`collect`, `solve`) |
| `requirements-calibration.txt` | 2 | pacchetti del Python di Windows |
| `scripts/download_sam3.py` | 3 | pesi di SAM 3 in `data/external/sam3-prepared` |
| `pipeline/real/segment.py`, `pipeline/common/vision.py` | 3 | stadio `segment` e caricamento di SAM 3 |
| `scripts/docker_shell.sh` | indice | costruisce l'immagine (`build`) ed entra nel container |
| `scripts/ros2_setup.sh` | 4 | compila lbr-stack FRI 1.16 e il kit |
| `scripts/robot_env.sh` | 4 | ambiente ROS del robot, dominio 30 (in ogni terminale) |
| `scripts/robot_tmux.sh` | 4 | driver + mirror + twin in tmux |
| `pipeline/real/fri_stream.py` | 4 | stadio `robot`: esegue il percorso validato |
| `third_party/medrob_iiwa_kit/` (`move_demo.py`, mirror, `cartesian_jog`) | 4 | programmi del laboratorio |
| `config/robot.yaml` | 4 | modello iiwa 7 R800, frame della base e della flangia, posa di casa |
| `config/surgical_environment.yaml` | 2, 5 | scena, topic della camera, `gripper_topic` (non usato) |
| `scripts/prepare_robotiq_description.py` (`python3 -m pipeline.prepare_assets`) | 5 | URDF della Robotiq dai file ufficiali |
| `config/graspgen.yaml` | 5, 6 | server GraspGen, inferenza, modello e TCP della pinza |
| `scripts/graspgen_demos.sh` | 6 | server GraspGen sul PC GPU (build, controlli, `server`) |
| `scripts/diagnose_graspgen_geometry.py`, `scripts/diagnose_graspgen_path.py` | 6 | diagnosi di prese e percorso |
