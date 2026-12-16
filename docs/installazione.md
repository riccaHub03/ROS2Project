# Installazione dell'ambiente: passi, versioni e scelte

Questa guida spiega **cosa** si installa, **dove**, **in che ordine** e **perché così**. Per usare l'attrezzatura dopo
l'installazione: [guida del laboratorio](guida/README.md).

## 1. Il quadro: cinque ambienti, ognuno con un motivo

| Ambiente | Dove | Contiene | Definito da |
|---|---|---|---|
| **Immagine Docker del progetto** | PC Ubuntu del laboratorio o portatile Windows (WSL2) | Ubuntu 22.04, ROS 2 Humble, pipeline reale, SAM 3 (CPU), PyBullet, client GraspGen, strumenti per robot e camera | `docker/Dockerfile`, `docker/requirements-container.txt` |
| **Workspace ROS 2 del robot** | dentro il progetto (`ROS2_workspace/`), compilato **nel container** | lbr-stack con FRI 1.16 e il kit del laboratorio | `ros2/workspace.repos`, `scripts/ros2_setup.sh` |
| **Python di Windows** (solo portatile) | Windows: venv in `%USERPROFILE%\.venvs\realsense` | `pyrealsense2`, OpenCV, numpy: legge la camera con i driver di Windows | `requirements-calibration.txt` |
| **Immagine GraspGen** | PC con GPU NVIDIA | GraspGen ufficiale, CUDA 12.1, torch 2.1 | `docker/graspgen-runtime.Dockerfile`, `scripts/graspgen_demos.sh` |
| **Ollama** | host (PC del laboratorio) o Windows | Qwen 3.5 4B / 9B | `scripts/run_ollama.sh` |

Gli ambienti sono separati **apposta**, quando le versioni delle librerie si escludono a vicenda. Due esempi: SAM 3 vuole
torch 2.14 e transformers 5.2, GraspGen torch 2.1 e transformers 4.46. Comunicano attraverso protocolli semplici: TCP/ZeroMQ, HTTP,
topic ROS 2 e file.

## 2. Prerequisiti

| PC | Serve |
|---|---|
| **Ubuntu 22.04 o 24.04 nativo** | Docker Engine (`docker` senza sudo: utente nel gruppo `docker`), git |
| **Windows 11 + WSL2** | WSL2 con Ubuntu (su questo portatile 24.04), Docker Engine **dentro la WSL** (qui 29.9), git nella WSL; per la camera un Python per Windows (python.org o `winget install Python.Python.3.12`) e facoltativamente `usbipd-win` e l'SDK RealSense |
| **PC con GPU** (GraspGen) | Linux x86_64, driver NVIDIA compatibile con CUDA 12.1 (serie 525 o successiva), Docker con NVIDIA Container Toolkit |

## 3. Installazione, passo per passo

### 3.1 Progetto e immagine (una volta)

```bash
git clone --recurse-submodules https://github.com/riccaHub03/ROS2Project.git && cd ROS2Project
bash scripts/docker_shell.sh build        # immagine "surgical-robotics" con il TUO UID/GID
```

- **Tempi e dimensioni.** Misurato su questo portatile: **3 minuti** con l'immagine base già scaricata; su un PC nuovo si aggiunge il
  download della base (alcuni GB). L'immagine pesa **7,8 GB**; il vecchio `ambiente_robotica_v3` ne pesava 15.
- **UID e GID.** `build` passa all'immagine il tuo UID e GID (vedi 4.8).
- **Controlli automatici.** La costruzione **si ferma da sola** se pip installa un OpenCV diverso da quello di apt, un numpy diverso da
  1.26.4 o un setuptools ≥ 80.

### 3.2 Il container (una volta)

```bash
bash scripts/docker_shell.sh                       # crea il container "surgical_ros2" ed entra
USB_DEVICES=1 bash scripts/docker_shell.sh         # su Ubuntu nativo con la camera collegata al PC: passa anche USB e video
```

Le volte successive lo stesso comando riapre il container. Le opzioni di creazione (rete, memoria condivisa, USB) si scelgono
**solo** alla creazione: per cambiarle `docker rm surgical_ros2` e di nuovo `docker_shell.sh`. Non si perde nulla, perché il
progetto sta sull'host.

### 3.3 Workspace del robot (nel container, una volta: 75 s misurati qui con `JOBS=4`, di più con meno core)

```bash
bash scripts/ros2_setup.sh               # JOBS=2 se il PC ha poca RAM
```

Clona lbr-stack alle revisioni di `ros2/workspace.repos`, imposta FRI 1.16, compila con colcon solo ciò che serve a `lbr_bringup`,
poi il kit del laboratorio e il suo twin PyBullet.

### 3.4 Modelli e file esterni (nel container, una volta)

```bash
env -u PYTHONPATH python3 -m pipeline.prepare_assets    # URDF di iiwa 7 e Robotiq 2F-140 in data/external
python3 scripts/download_sam3.py                         # pesi di SAM 3 in data/external/sam3-prepared (serve l'accesso HF)
```

`env -u PYTHONPATH` serve perché ogni terminale del container carica ROS, e con ROS caricato `import xacro` prenderebbe lo xacro di
ROS invece della versione fissata 2.1.1. Per `download_sam3.py` serve prima `hf auth login` con un account che abbia l'accesso
a `facebook/sam3`.

### 3.5 Ollama

- PC del laboratorio: Ollama "del progetto" in `.local/ollama/`, avviato con `bash scripts/run_ollama.sh`; poi `ollama pull qwen3.5:4b`
  (e `qwen3.5:9b`).
- Portatile Windows: Ollama per Windows, con `OLLAMA_HOST=0.0.0.0` perché il container lo raggiunga.

### 3.6 Solo portatile Windows: Python per la camera

```powershell
py -3.12 -m venv $env:USERPROFILE\.venvs\realsense       # PowerShell
```
```bash
bash scripts/rs_windows.sh -m pip install -r requirements-calibration.txt    # WSL, nella radice del progetto
```

### 3.7 Solo PC con GPU: GraspGen

```bash
bash scripts/graspgen_demos.sh init && bash scripts/graspgen_demos.sh check-gpu
bash scripts/graspgen_demos.sh models && bash scripts/graspgen_demos.sh build && bash scripts/graspgen_demos.sh smoke-gpu
```

Dettagli in [docs/graspgen.md](graspgen.md).

### 3.8 Verifica

```bash
python3 -m unittest discover -s tests          # nel container: nessun dispositivo, nessuna rete
python3 scripts/check_connections.py           # WSL o host: collegamenti di camera e robot
bash scripts/check_all.sh --llm-model qwen3.5:4b   # nel container: servizi, calibrazione, robot, camera
```

Risultato atteso dei test, dopo 3.3 e 3.4 e con il submodule GraspGen inizializzato: **211 test, OK**, con 1 saltato (quello
pensato per i PC senza ROS). Senza i file di 3.4 o senza il submodule, decine di test falliscono per file mancanti: non è un
problema dell'immagine.

Se il progetto è un **git worktree** va montata nel container tutta la cartella del progetto, non solo il worktree: il `.git` dei
submodule rimanda con un percorso relativo alla cartella `.git` del progetto principale.

## 4. Perché queste scelte

### 4.1 Docker invece di conda per il progetto

| Criterio | Docker (scelto) | conda (RoboStack) |
|---|---|---|
| ROS 2 | pacchetti **ufficiali** apt di Humble per Ubuntu 22.04, la piattaforma di riferimento ("Tier 1") di Humble | ROS ricompilato dalla comunità su conda-forge: versioni in ritardo, non tutti i pacchetti (ros2_control, MoveIt, realsense2_camera) |
| Codice C++ compilato da noi (lbr-stack) | stesso compilatore e stessa libstdc++ dei pacchetti ROS di apt | compilatori di conda-forge mescolati a librerie di sistema: errori di ABI e di link difficili da capire |
| Stessi strumenti su PC diversi | identico su Ubuntu nativo e su WSL2 | da rifare a mano su ogni macchina |
| Riproducibilità | Dockerfile + impronta della base + blocco pip: si ricostruisce uguale | `environment.yml` aiuta, ma i pacchetti di sistema restano fuori |
| Isolamento | non tocca il sistema dell'host | ambienti isolati, ma ROS deve convivere con il sistema |
| Costi | immagine grande (vedi sezione 6); finestre, USB e rete vanno passate con opzioni | nessun livello in più |

La scelta decisiva è **ROS 2 ufficiale + codice C++ compilato**: è il caso in cui Docker sopra Ubuntu 22.04 funziona senza sorprese.

### 4.2 venv per il Python di Windows (conda resta possibile)

Sul portatile la camera si legge da Windows e servono solo tre pacchetti pip già compilati: `pyrealsense2`, `opencv-python`, `numpy`.
`venv` fa parte di Python, quindi non serve un installatore in più, ed è leggero: circa 200 MB, contro i 350 MB dell'ambiente conda
più Miniconda. Su un PC che ha già conda va bene anche un ambiente conda: `rs_windows.sh` cerca prima il venv, poi conda.

### 4.3 Niente venv dentro il container

`rclpy` e i messaggi ROS sono compilati per il Python di sistema di Ubuntu 22.04 (3.10). Un venv dovrebbe vedere i pacchetti di
sistema (`--system-site-packages`) e aggiungerebbe solo un livello di confusione: l'isolamento lo dà già il container.

### 4.4 ROS 2 Humble

- È una versione **LTS**, supportata fino a **maggio 2027**.
- Il **kit del laboratorio** (`medrob_iiwa_kit`) è provato su Ubuntu 22.04 + Humble, e il driver usato è lbr-stack
  **humble-v2.2.3**: è la combinazione che ha già mosso il robot del laboratorio.
- ros2_control, MoveIt e `realsense2_camera` hanno pacchetti binari maturi per Humble.
- **Da pianificare:** la migrazione a Jazzy (Ubuntu 24.04, supporto fino al 2029) prima di maggio 2027. Richiede di rifare kit e
  workspace su Jazzy e di riprovarli sul robot.

### 4.5 Ubuntu 22.04, Python 3.10, GCC 11

Non sono scelte libere: li impone Humble. I pacchetti apt di Humble sono compilati con GCC 11 e per Python 3.10. Il nostro codice
C++ (lbr-stack, il kit) deve usare lo stesso compilatore e la stessa libreria standard C++ per collegarsi alle librerie ROS di
apt: per questo si usa `build-essential` di Ubuntu e non un altro compilatore.

### 4.6 colcon e GCC non sono alternative

Lavorano a livelli diversi:

```
colcon (ordina e compila i pacchetti del workspace)
  └─► CMake / ament_cmake (configura ogni pacchetto C++)  ·  setuptools (pacchetti Python)
        └─► GCC/G++ 11 (compila il C++)
```

`ros2_setup.sh` chiama colcon con `--packages-up-to lbr_bringup`, cioè solo i pacchetti che servono, con `--symlink-install`
(modificare un file Python non richiede ricompilare) e `-DCMAKE_BUILD_TYPE=Release` (codice ottimizzato per il ciclo FRI di 10 ms).

### 4.7 lbr-stack compilato, e non installato da apt

- Serve **FRI 1.16**, la versione del controller del laboratorio: 1.15 e 1.16 non si parlano.
- Le revisioni sono **fissate per commit**, le stesse del kit del laboratorio.
- Si compila **nel container e non nell'immagine**, perché dipende dal kit che sta in `third_party/` dentro il progetto: così
  l'immagine resta generica e si ricompila in 10–20 minuti. `ROS2_workspace/` sta nel progetto e sopravvive ai container.

### 4.8 Utente con il tuo UID, non root

Il vecchio container lavorava come root, e ogni file creato nel progetto (compilazioni, output, `__pycache__`) diventava di root
sull'host. Git rifiutava i repository clonati ("dubious ownership") e a volte servivano permessi speciali per cancellare.
L'immagine ora crea un utente con lo **stesso UID/GID** di chi la costruisce: i file restano tuoi. `sudo` senza password resta
disponibile per apt e rosdep.

### 4.9 Base `desktop-full` e fissata per impronta

- `desktop-full` porta RViz, rqt, Qt, `cv_bridge` e `image_transport`: le finestre del kit e la camera li usano.
- È la base del container in cui la pipeline è stata provata. Il costo è Gazebo, che non si usa (circa 1 GB).
- L'**impronta** (`@sha256:…`) fissa i pacchetti di base: lo stesso tag `humble-desktop-full` viene ripubblicato con pacchetti più
  nuovi.

### 4.10 PyTorch solo CPU

- SAM 3 gira sulla CPU del container: funziona su ogni portatile, anche senza NVIDIA, e senza passare la GPU dentro WSL e Docker.
- La GPU, dove c'è, serve a GraspGen, che ha la sua immagine.
- Le ruote solo CPU non contengono le librerie CUDA: l'immagine resta più piccola e si costruisce più in fretta.

### 4.11 numpy 1.26.4 e OpenCV di apt

- `python3-opencv` (4.5.4) e `cv_bridge` di Humble sono compilati per **numpy 1.x**: numpy 2 li rompe. 1.26.4 è l'ultima 1.x.
- L'OpenCV di apt ha le **finestre** (GTK), che servono agli script di calibrazione.
- `opencv-python(-headless)` da pip lo nasconderebbe: niente finestre, e un'ABI diversa da quella di `cv_bridge`.

### 4.12 Versioni esatte (blocco) e come aggiornarle

`docker/requirements-container.txt` contiene **tutti** i pacchetti pip a versione esatta: i 42 di `pip freeze`, dipendenze indirette
comprese, più setuptools, che `pip freeze` non elenca e va fissato a mano. torch e torchvision sono nel Dockerfile. Sono quelli del container in cui la pipeline è stata provata. Con intervalli come `>=` la stessa
ricostruzione darebbe un ambiente diverso ogni mese.

Per aggiornare un pacchetto:
1. cambiare la riga;
2. `bash scripts/docker_shell.sh build`;
3. nel nuovo container `python3 -m unittest discover -s tests`, `check_all.sh` e una prova della pipeline;
4. riscrivere il blocco con `pip3 freeze --path /usr/local/lib/python3.10/dist-packages`;
5. commit.

### 4.13 Opzioni del container

| Opzione | Perché |
|---|---|
| `--network host` | FRI usa UDP 30200 verso il controller: la scheda con 192.168.10.11 deve essere quella dell'host. Usano la stessa rete anche il ponte della camera (porta 50551), Ollama (11434) e il tunnel di GraspGen (5556) |
| `--ipc host` | le immagini della camera viaggiano su DDS con memoria condivisa; il `/dev/shm` predefinito del container (64 MB) è piccolo per immagini grandi e Fast DDS segnalava "SHM Transport not supported" |
| `-v <progetto>:/workspace` | il codice e i risultati restano sull'host: il container si ricrea senza perdere nulla |
| WSLg o X11 | finestre di RViz, del kit e della calibrazione sullo schermo dell'host |
| `USB_DEVICES=1` (facoltativa) | `-v /dev:/dev` e le regole per i dispositivi video (81) e USB (189): la RealSense e gli adattatori USB collegati al PC Linux |
| `HF_HOME=/workspace/.cache/huggingface` | i pesi scaricati da Hugging Face stanno nel progetto e sopravvivono quando il container viene ricreato |

### 4.14 GraspGen in un'immagine separata

GraspGen richiede CUDA 12.1, torch 2.1.0 e transformers 4.46.3, incompatibili con l'ambiente di SAM 3 (torch 2.14, transformers 5.2).
Il modello resta nel submodule ufficiale senza modifiche; la pipeline usa solo il client ZeroMQ, che è leggero (pyzmq, msgpack).

### 4.15 RealSense 2.59.2 ovunque

SDK di Windows, `pyrealsense2` (Windows e container) e `ros-humble-librealsense2` sono tutti alla 2.59.2: una registrazione `.db3`
fatta su Windows si legge e si riproduce uguale nel container.

## 5. Versioni usate

| Componente | Versione | Dove è fissata |
|---|---|---|
| Ubuntu / Python / GCC / CMake (container) | 22.04 / 3.10.12 / 11.4.0 / 3.22.1 | base dell'immagine |
| ROS 2 | Humble, `desktop-full` 0.10.0, immagine `osrf/ros:humble-desktop-full@sha256:1db1e4e9…` | `docker/Dockerfile` |
| lbr-stack | `fri` 1995140 (ramo 1.16), `lbr_fri_idl` e422bff, `lbr_fri_ros2_stack` 52f816b (humble-v2.2.3) | `ros2/workspace.repos` |
| PyTorch | torch 2.14.1+cpu, torchvision 0.29.1+cpu | `docker/Dockerfile` |
| SAM 3 | transformers 5.2.0, huggingface_hub 1.33.0, pesi `facebook/sam3` | `docker/requirements-container.txt` |
| Numerica / simulazione | numpy 1.26.4, scipy 1.15.3, pybullet 3.2.7, trimesh 5.2.0, xacro 2.1.1 | `docker/requirements-container.txt` |
| Strumenti Python di installazione | setuptools 78.1.0 (< 80 per colcon); pip 22.0.2 di Ubuntu | `docker/requirements-container.txt` |
| OpenCV (container) | 4.5.4 di apt | `docker/Dockerfile` (`python3-opencv`) |
| RealSense | librealsense2 2.59.2 (apt), pyrealsense2 2.59.2.11152, SDK Windows 2.59.2 | Dockerfile, blocco, `requirements-calibration.txt` |
| Client GraspGen | pyzmq 27.1.0, msgpack 1.1.2, msgpack-numpy 0.4.8 | blocco, `requirements-graspgen-client.txt` |
| GraspGen (GPU) | commit 2dd8852, CUDA 12.1, torch 2.1.0, transformers 4.46.3 | `config/graspgen.yaml`, `docker/graspgen-runtime.Dockerfile` |
| Python di Windows | 3.12, pyrealsense2 2.59.2.11152, OpenCV 4.x (< 5) | `requirements-calibration.txt` |
| LLM | Qwen 3.5 4B / 9B su Ollama | `--llm-model` |

I pacchetti apt di ROS non sono fissati riga per riga: seguono il repository di Humble, i cui aggiornamenti mantengono la
compatibilità all'interno della distribuzione. L'impronta della base fissa tutto ciò che c'era al momento della scelta.

## 6. Dal vecchio container al nuovo

Il container usato finora (`container_ROS2_v3`, immagine `ambiente_robotica_v3`) veniva da una versione precedente del Dockerfile
più circa 4 GB di installazioni **fatte a mano**: non si poteva ricostruire. La nuova immagine contiene le stesse versioni, ma
scritte in file. Per passare:

1. `bash scripts/docker_shell.sh build`, poi `bash scripts/docker_shell.sh` (nuovo container `surgical_ros2`).
2. **Una volta, sull'host:** `sudo chown -R "$(id -u):$(id -g)" ROS2_workspace data logs` (e le altre cartelle che il vecchio
   container ha scritto come root), poi nel nuovo container `bash scripts/ros2_setup.sh`.
3. SAM 3: `--sam3-model data/external/sam3-prepared`, oppure di nuovo `download_sam3.py` (la cache del vecchio container stava in
   `/root/.cache`).
4. Verifica (3.8). Il vecchio container si può tenere finché il nuovo non ha superato le prove.

## 7. Problemi trovati costruendo l'ambiente, e come sono risolti

Registro della revisione del 3 dicembre 2026: ogni voce è stata riprodotta e poi verificata dopo la correzione.

| Problema | Effetto | Correzione |
|---|---|---|
| Container provato fatto in parte a mano (circa 4 GB senza un file che li descriva) | ambiente non ricostruibile | Dockerfile + blocco esatto delle versioni ricavato da quel container |
| Base e pacchetti pip senza versione (`torch`, `transformers>=`, …) | ogni ricostruzione dava un ambiente diverso | impronta della base, blocco completo, verifica durante la costruzione |
| torch portava **setuptools 84**, colcon vuole < 80 | compilazione dei pacchetti Python con colcon a rischio | `setuptools==78.1.0` nel blocco e controllo nella costruzione |
| `opencv-python-headless` da pip in `requirements.txt` | avrebbe nascosto l'OpenCV di apt: niente finestre di calibrazione, ABI diversa da `cv_bridge` | OpenCV solo da apt; la costruzione si ferma se cv2 non è quello di apt |
| Container come **root** | file del progetto di proprietà di root, git "dubious ownership" | utente con il tuo UID/GID e `sudo` senza password |
| `USER uid:gid` nel Dockerfile | l'utente perdeva i gruppi `video`, `plugdev`, `dialout` | `USER uid` |
| I terminali `docker exec` non caricavano ROS | `ros2` e `rclpy` mancanti nei terminali nuovi | ROS, workspace e `PYTHONPATH` in `/etc/bash.bashrc` |
| `ffmpeg` mancante | `--sim-video` falliva; il test del video delle evidenze veniva saltato | `ffmpeg` nell'immagine; ora il test gira e passa |
| `lbr_moveit` installa un pacchetto Python chiamato `scripts` | con il workspace del robot caricato, `from scripts.test_clip_sim import …` falliva (stadio `simulate`), **anche nel vecchio container** con `robot_env.sh` | `scripts/__init__.py`: la cartella del progetto è un pacchetto vero e viene prima nel `PYTHONPATH` |
| `/dev/shm` di 64 MB nel container | immagini della camera su DDS con memoria condivisa a rischio, avviso "SHM Transport not supported". Il 16/12 sul robot vero: spawner del driver morti dopo 30 s, niente `/lbr/joint_states` | `--ipc host` in `docker_shell.sh`; `robot_env.sh` avvisa e pulisce i segmenti orfani, `check_robot.sh`/`check_camera.sh` lo controllano |
| Con ROS caricato `import xacro` prende lo xacro di ROS | URDF preparati con una versione diversa da quella fissata | `env -u PYTHONPATH python3 -m pipeline.prepare_assets` |

Verifiche fatte sulla nuova immagine:
- utente, gruppi e `sudo`;
- ROS nei terminali `docker exec`;
- toolchain (Ubuntu 22.04.5, Python 3.10.12, GCC 11.4.0, CMake 3.22.1, setuptools 78.1.0);
- strumenti di diagnosi;
- OpenCV con finestre;
- tutti gli import della pipeline, compreso `Sam3Model`;
- `ros2_setup.sh` completo da utente normale, con lbr-stack FRI 1.16 e il kit compilati e i file di tua proprietà;
- `prepare_assets`;
- la suite completa (211 test, OK).

**Non provati con l'immagine nuova:** camera, robot e GraspGen veri. Sono collegamenti esterni, da rifare alla prossima sessione in
laboratorio.
