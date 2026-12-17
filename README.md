# Pick-and-place di strumenti chirurgici con il KUKA LBR iiwa 7

Una frase dell'operatore ("passami le pinze dal vassoio 2 al vassoio 1") diventa un movimento del robot reale:

```
frase ──Qwen (Ollama)──> piano
camera RealSense D456 ──> immagine + profondità ──SAM 3──> maschera ──Qwen──> zona di presa
nuvola di punti ──GraspGen (PC con CUDA)──> prese ──PyBullet──> percorso validato ──FRI 1.16──> KUKA iiwa 7
```

## Due versioni, alla pari: scegli quella del tuo PC

Il codice sta nei due branch qui sotto. Questo branch (`main`) è solo l'indice.

| | [`windows-wsl`](https://github.com/riccaHub03/ROS2Project/tree/windows-wsl) | [`linux-native`](https://github.com/riccaHub03/ROS2Project/tree/linux-native) |
|---|---|---|
| PC | portatile **Windows 11 con WSL2** | PC con **Ubuntu 22.04** installato direttamente |
| Container ROS 2 | nella WSL, finestre via WSLg | sul PC, finestre X11 |
| Camera RealSense | su Windows: il Python di Windows la manda al container col ponte TCP 50551 | USB al PC: `realsense2_camera` nel container |
| Rete del robot (FRI, UDP 30200) | IP sulla scheda di Windows, WSL in rete *mirrored* | IP sulla scheda Ethernet del PC |
| Ollama (Qwen) | Ollama per Windows | `run_ollama.sh` sul PC |
| GraspGen | PC con la GPU, tunnel SSH | PC con la GPU, tunnel SSH |
| Script fuori dal container | `scripts/wsl/`, `scripts/windows/` | `scripts/pc/` |
| Guida ufficiale (PDF) | [guida Windows + WSL](https://github.com/riccaHub03/ROS2Project/blob/windows-wsl/docs/guida_ufficiale/guida_pipeline.pdf) | [guida PC Linux](https://github.com/riccaHub03/ROS2Project/blob/linux-native/docs/guida_ufficiale/guida_pipeline.pdf) |

```bash
git clone --recurse-submodules -b windows-wsl  https://github.com/riccaHub03/ROS2Project.git   # portatile Windows, nella WSL
git clone --recurse-submodules -b linux-native https://github.com/riccaHub03/ROS2Project.git   # PC con Ubuntu
```

## Cosa hanno in comune

Le due versioni hanno la stessa pipeline (`pipeline/`, `run_pipeline_real.py`), la stessa configurazione (`config/`), la stessa
immagine Docker (`docker/`), gli stessi script del container (`scripts/container/`) e del PC con la GPU (`scripts/gpu/`), e gli
stessi repository esterni in `third_party/`: il kit del laboratorio `medrob-iiwa-kit`, la calibrazione `iiwa-d456-calibration` e
GraspGen di NVlabs. Cambia solo quello che sta fuori dal container: camera, rete, Ollama, finestre.

Una correzione alla parte comune va fatta in **tutti e due** i branch (per esempio con `git cherry-pick`).

## Storia

Fino al commit `8d70ad5` questo branch conteneva le due configurazioni mescolate; da lì sono nati i due branch.
