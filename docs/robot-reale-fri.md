# Robot reale: medrob-iiwa-kit, FRI e lo stadio `robot` della pipeline

Questa guida spiega come il progetto parla con il KUKA LBR iiwa 7 reale, cosa è stato integrato, i conflitti risolti nel Docker e come
si collega la pipeline reale. **Nulla di tutto questo è stato provato sul robot fisico**: è provato sull'hardware finto di lbr-stack
(vedi "Cosa è verificato").

## 1. Come comunica il robot: Ethernet, non USB

Il KUKA non ha una porta USB di comando. Il percorso è:

```
programma (ROS 2) --/lbr/command/joint_position, 100 Hz--> driver lbr_fri_ros2 --FRI, UDP porta 30200, ciclo 10 ms-->
controller KUKA (applicazione LBRServer sulla smartPAD) --> robot
                      <-- /lbr/joint_states e /lbr/state (stato misurato, sessione FRI, modalità T1/T2/AUT)
```

- Il cavo va nella porta **X66** del controller KUKA. Il controller è `192.168.10.10`; il computer deve avere **192.168.10.11/24**,
  senza gateway (il controller invia solo a quell'indirizzo).
- L'**USB entra solo come adattatore USB-Ethernet** sul PC. Il computer vede una scheda di rete come un'altra.
- FRI è UDP in tempo reale (10 ms): un ponte applicativo (come quello della RealSense, che è TCP) aggiungerebbe ritardo e jitter e
  non va bene. La scheda con l'IP giusto deve stare **dove gira il driver**, cioè dentro la WSL/container.

## 2. Cosa è stato integrato

| Cosa | Dove |
|---|---|
| Il kit del laboratorio (subtree, upstream `jackysqing-max/medrob-iiwa-kit` @ `196769a`) | `third_party/medrob_iiwa_kit/` |
| lbr-stack con **FRI 1.16** (unico workspace) | `ros2/workspace.repos` → `ROS2_workspace/` |
| Build e ambiente nel container | `scripts/container/ros2_setup.sh`, `scripts/container/robot_env.sh`, `scripts/container/robot_tmux.sh` |
| Controlli prima della sessione | `pipeline/real/checks.py`, `scripts/check_{robot,camera,calibration,services,all}.sh` |
| Dipendenze del Docker | `docker/Dockerfile` |
| **Stadio `robot`**: manda alla pipeline il percorso validato in PyBullet | `pipeline/real/fri_stream.py`, flag `--execute-robot` in `run_pipeline_real.py` |

Il kit è vendorizzato **senza modifiche** (si aggiorna con `git subtree pull --prefix=third_party/medrob_iiwa_kit
https://github.com/jackysqing-max/medrob-iiwa-kit.git main --squash`). Tutto quello che serve al nostro progetto sta fuori da
`third_party/`.

## 3. Conflitti e dipendenze risolti

| Problema | Risoluzione |
|---|---|
| **FRI 1.15 contro 1.16.** Il vecchio `ROS2_workspace` aveva `fri` al ramo 1.15 (e `llm_ros`, `sam3_ros`, non usati dalla pipeline); il controller del laboratorio parla 1.16 e le due versioni non sono compatibili | **Rimossa la 1.15**: `ros2/workspace.repos` ora fissa `fri` al ramo 1.16 (`1995140`), `lbr_fri_idl` e `lbr_fri_ros2_stack` `humble-v2.2.3`; `scripts/container/ros2_setup.sh` porta `ROS2_workspace` a 1.16 (anche se era gia' compilato con la 1.15) e imposta `minor_version: 16`. `python3 -m pipeline.real.checks robot` controlla la versione installata |
| **Twin PyBullet duplicato.** Il kit porta `lbr_pybullet_ros`, versione più recente della `robot-visual-simulation-platform` usata dalla vecchia simulazione | Resta solo quella del kit, per il mirror, compilata nella sua cartella; la simulazione grafica del progetto è stata rimossa |
| Il container non ha `ip`, `ss`, `ping`, `lsusb`, `tmux` né `gnome-terminal` (gli script del kit li usano) | Aggiunti al Dockerfile (`iproute2`, `iputils-ping`, `usbutils`, `tmux`). Le tre finestre del kit si aprono in tmux con `scripts/container/robot_tmux.sh` |
| `rosdep install` ha aggiunto pacchetti non presenti nell'immagine | `ros-humble-joint-state-publisher`, `-gui`, `ros-humble-moveit-servo` aggiunti al Dockerfile |
| `vcs import` fallisce in un git worktree dentro il container (il `.git` punta a un percorso dell'host) | `ros2_setup.sh` clona con `git` da `/` (stesse revisioni di `workspace.repos`) |
| `nmcli` (NetworkManager) negli script di rete del kit | non c'è nel container né nella WSL: la rete si configura nella WSL con `ip` (sezione 4) |
| Profilo DDS del kit (`FASTRTPS_DEFAULT_PROFILES_FILE`, solo localhost) | Lo carica `robot_env.sh`; non va caricato nei terminali che devono parlare con nodi ROS su altri computer. Nel container compare "SHM Transport not supported": è un avviso, il trasporto UDP locale funziona (provato). Con `--ipc=host` in `docker run` sparisce |
| Python | `/usr/bin/python3` del container ha già pybullet 3.2.7, numpy 1.26.4, PyQt5, PyYAML: soddisfa `lbr_pybullet_ros/requirements.txt` |

Il kit non ha un file LICENSE proprio; lbr-stack e `lbr_pybullet_ros` sono Apache-2.0 (da README del kit).

## 4. Collegare il PC al robot (WSL2 + Docker)

Il container usa `--network host`: vede le interfacce **della WSL**. Quindi la scheda con `192.168.10.11` deve apparire nella WSL.
Sul PC ci sono due vie. **Non ho potuto provare nessuna delle due: serve il cavo e il robot.**

### Via A (USB-Ethernet con `usbipd`)

Adattatori che la WSL (kernel 6.18.58) supporta, perché i moduli sono presenti: **ASIX** (`asix`, AX88179/AX88772), **CDC-ECM/NCM**
(`cdc_ether`, `cdc_ncm`), **Realtek in modalità ECM** (`r8153_ecm`), LAN78xx. **Non** i Realtek RTL8152/RTL8153 in modalità nativa
(manca `r8152`): con quelli non compare nessuna interfaccia.

1. PowerShell **da amministratore**, con l'adattatore inserito:
   ```powershell
   usbipd list                          # trova il BUSID, es. 2-3, dell'adattatore Ethernet
   usbipd bind --busid 2-3              # una volta sola
   usbipd attach --wsl --busid 2-3      # a ogni inserimento; Windows non lo vede più
   ```
2. Nella WSL (non nel container):
   ```bash
   lsusb                                # l'adattatore deve comparire
   ip -br link                          # compare una eth1 (o enx...)
   sudo modprobe ax88179_178a || sudo modprobe cdc_ether    # se la scheda non appare da sola
   sudo ip addr add 192.168.10.11/24 dev eth1 && sudo ip link set eth1 up
   ping -c 3 192.168.10.10              # il controller deve rispondere (cavo in X66, controller acceso)
   ```
   Nessun gateway. Se ci sono altre reti su 192.168.10.x (es. un Wi-Fi), scollegale.
3. La configurazione IP va rifatta a ogni riavvio della WSL (si può mettere in uno script). Nel container, con `--network host`, `ip -br addr`
   mostra la scheda.

### Via B (cavo nella porta Ethernet del PC + rete "mirrored")

Il PC ha già una scheda Ethernet integrata (Intel I219-V, ora scollegata). Evita l'USB:

1. Crea `C:\Users\ricca\.wslconfig` (non esiste ancora):
   ```ini
   [wsl2]
   networkingMode=mirrored
   ```
   poi `wsl --shutdown` da PowerShell e riapri la WSL. **Cambia la rete di tutta la WSL** (anche Docker e il ponte della RealSense):
   riprova quelli dopo il cambio.
2. In Windows imposta sulla scheda Ethernet l'IP fisso `192.168.10.11`, maschera `255.255.255.0`, nessun gateway.
3. Il firewall: UDP **30200 in ingresso** da `192.168.10.10`, sia in Windows Defender sia in quello di Hyper-V per la WSL
   (PowerShell amministratore): `Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow`
   (o una regola mirata sulla porta). Senza, il driver aspetta per sempre con `Awaiting robot heartbeat`.
4. Nella WSL `ip -br addr` deve mostrare `192.168.10.11`; `ping -c 3 192.168.10.10`.

In uso dal 16 dicembre 2026: **Via B** (provata: 100 pacchetti FRI/s, driver + LBRServer in T1). Se nessuna delle due funziona,
resta un PC con Ubuntu 22.04 nativo: branch `linux-native` del repository.

## 5. Installare e provare senza robot

Dentro il container (`bash scripts/wsl/docker_shell.sh`, dalla cartella del progetto, **non** dal worktree se vuoi i percorsi finali):

```bash
bash scripts/container/ros2_setup.sh          # 10-20 minuti; clona lbr-stack FRI 1.16, installa le dipendenze, compila, compila il kit e il twin
source scripts/container/robot_env.sh        # in OGNI terminale per il robot
```

Provato qui (container `container_ROS2_v3`, Ubuntu 22.04 + Humble): la compilazione termina con `EXIT=0` in circa 15 minuti, e con
l'hardware finto di lbr-stack:

- `move_demo.py` del kit: 3091 comandi, scarto massimo comando-misura 0,24 gradi;
- il nostro `fri_stream` su un percorso a 9 fasi: 909 comandi, scarto massimo 0,003 rad, le tre pause per la pinza, il log CSV. Sull'hardware finto
  non c'è `/lbr/state`: serve `--mock-hardware` (`--robot-mock-hardware` nella pipeline), senza la quale l'esecutore rifiuta di partire.

I test offline completi del kit sono `bash third_party/medrob_iiwa_kit/scripts/test_all_mock.sh` (circa 10 minuti, non eseguiti per intero).

## 6. Avviare il robot (sempre: driver prima, LBRServer dopo)

1. Rete pronta e `ping 192.168.10.10` che risponde (sezione 4).
2. `bash scripts/container/robot_tmux.sh` apre driver (dominio 30), finestra del mirror con il twin (dominio 87) e nodo mirror. Per il solo driver:
   ```bash
   source scripts/container/robot_env.sh
   ros2 launch lbr_bringup hardware.launch.py ctrl:=lbr_joint_position_command_controller model:=iiwa7
   ```
   Stampa `Awaiting robot heartbeat` una volta al secondo finché LBRServer non parte.
3. smartPAD: Applicazioni → `LBRServer`; nei dialoghi `10` (ms), `192.168.10.11`, `POSITION_CONTROL`, `POSITION`.
   **T1**: tieni premuti consenso e Start per tutta la sessione. **AUT**: Start una volta.
4. Controllo: `ros2 topic echo --once /lbr/state` deve mostrare `session_state: 4` (COMMANDING_ACTIVE); `operation_mode` 0 in T1, 2 in AUT.

Regole del kit da non dimenticare: un solo driver alla volta (porta 30200); prima prova sempre in **T1**, lenta; il controller tiene l'ultimo
comando ricevuto, quindi il primo comando deve essere la posa misurata (lo fa lo stadio `robot`); per fermare: rilascia il consenso (T1),
STOP o arresto di emergenza, oppure Ctrl-C.

## 7. Come entrano i comandi nella pipeline reale

### Il punto di aggancio

La pipeline reale oggi finisce con `grasp` (GraspGen) e lo stadio `simulate`, che pianifica in PyBullet con l'iiwa 7 e lo salva in
`<out>/simulation/graspgen_sim_joint_path.npz`: 9 array `phase_0 … phase_8` (N×7, radianti, 240 Hz): Avvicinamento, Discesa, Chiusura
pinza, Sollevamento, Trasferimento, Deposito, Apertura pinza, Risalita, Rientro. I giunti sono quelli del robot reale (`lbr_A1…A7`). Quel file
è **l'interfaccia verso il robot**: è già validato su limiti dei giunti, IK e collisioni con tavolo, vassoi e auto-collisioni.

```
… grasp → simulate (PyBullet) → robot (nuovo) → [video]
                                   │
                                   └─ fri_stream: percorso a 240 Hz → 100 Hz → /lbr/command/joint_position → driver → FRI → KUKA
```

### Cosa fa lo stadio `robot` (`pipeline/real/fri_stream.py`)

Riprende le regole del `move_demo.py` del laboratorio e aggiunge quelle della pipeline:

1. legge i giunti misurati, la sessione FRI e la modalità; senza `COMMANDING_ACTIVE` non parte; in AUT serve `--robot-aut`;
2. **parte dalla posa misurata**: se il percorso inizia a più di 0,03 rad aggiunge un avvicinamento morbido (entro 0,35 rad), oltre
   **rifiuta** (porta prima il robot vicino a casa in T1);
3. rallenta uniformemente il percorso (la geometria validata non cambia) fino a ≤ 0,2 rad/s per giunto (`--robot-vmax`, mai oltre 0,3);
4. rifiuta ogni punto a meno di 10 gradi dai limiti dei giunti;
5. stampa il piano e chiede di scrivere **`MOVE`**; non esiste `--yes`;
6. invia a 100 Hz e si ferma se: i joint states si fermano, la sessione esce da `COMMANDING_ACTIVE`, cambia la modalità, o comando e misura
   differiscono di oltre 0,08 rad. Dopo un arresto non invia più nulla: il robot resta fermo;
7. a ogni **fase con la pinza** (dopo Avvicinamento: apri; dopo Chiusura: chiudi; dopo Apertura: apri) si ferma e chiede all'operatore di
   azionare la pinza e premere Invio: **la pinza non è comandata da FRI**;
8. scrive `real_robot_execute.json` e un CSV (comando e misura a ogni passo).

### Come si usa

```bash
source scripts/container/robot_env.sh
# 1. a secco: mostra il piano e i controlli, non usa ROS, non invia nulla
python3 -m pipeline.real.fri_stream --path data/outputs/<run>/simulation/graspgen_sim_joint_path.npz --dry-run
# 2. dentro la catena (richiede --simulate-deposit), prima solo il piano:
python3 run_pipeline_real.py --source ros2 --simulate-deposit --execute-robot --robot-dry-run ...
# 3. con il robot in T1, driver e LBRServer attivi (lo stadio chiede MOVE):
python3 run_pipeline_real.py --source ros2 --simulate-deposit --execute-robot --robot-vmax 0.1 ...
# o solo lo stadio, su un percorso già simulato:
python3 run_pipeline_real.py --from-stage robot --stop-after robot --execute-robot --simulate-deposit --out-dir data/outputs/<run> ...
```

### Come è agganciato nel codice (dove modificare se cambia qualcosa)

- `pipeline/real/pipeline.py`: `STAGES` ha `robot` dopo `simulate`; `build_steps` aggiunge `Step("robot", …)` solo con `--execute-robot`;
  `simulated_joint_path()` legge `real_simulation_preview.json` per sapere da quale batch di candidati GraspGen viene il percorso.
- `pipeline/real/fri_stream.py`: la logica pura (`load_phases`, `resample`, `approach`, `limit_problems`, `build_plan`, `guard`) è testata
  in `tests/test_fri_stream.py`; la parte ROS 2 è la sola classe `Robot` (importa `rclpy` e `lbr_fri_idl` solo quando serve).
- **Le protezioni del progetto non sono state toccate.** `robot_profile` continua a rifiutare `motion_enabled: true` e a scrivere
  `hardware_motion_allowed: false`: significa "nessun esecutore fisico validato" e lo era. Lo stadio `robot` è un'attivazione esplicita e
  separata (flag, `MOVE`, T1), con il suo report. Decidere se e quando alzare quelle protezioni resta una scelta vostra.

### Alternativa: usare il mirror del kit

Il kit ha anche il **mirror**: un twin PyBullet (dominio 87) che il robot reale segue, e `twin_program` per piccoli programmi di prova
(`ros2 run medrob_lab_demos twin_program programs/line_x_30mm.json`). Ogni giunto resta entro ±20 gradi dalla posa in cui hai armato il
mirror e la velocità è limitata: va bene per verificare il collegamento e muovere poco, non per un pick-and-place su tutto il tavolo.
Per questo lo stadio `robot` invia direttamente il percorso che la pipeline ha già validato.

## 8. Limiti noti (da leggere prima del primo movimento)

- **La validazione è solo PyBullet**: tavolo, vassoi e auto-collisioni nominali. Gli ostacoli reali (persone, strumenti, cavi, la telecamera)
  non sono modellati; il TCP e il montaggio della Robotiq non sono calibrati (`flange_gripper_mount_calibrated: false`).
- La posa di partenza del percorso simulato è quella di casa del modello (`config/robot.yaml`, `home_positions_rad`): il robot reale deve
  stare lì (o vicino).
- Stesso `fri` 1.16 del controller del laboratorio: non verificato sul **nostro** controller; se il controller fosse un'altra versione di FRI
  la sessione non si apre (`Timeout before FRI connection quality reached GOOD`).
- L'esecutore è provato solo sull'hardware finto (nessuna sessione FRI, nessun controllo di modalità/consenso): quei rami (`guard` con sessione e
  modalità) sono coperti dai test unitari ma non da una sessione reale.
- Senza `/lbr/state` l'esecutore non parte (il robot vero non va scambiato per quello finto); se `/lbr/state` smette di arrivare
  durante il moto (oltre 0,25 s) si ferma, come per i joint states.
- Il percorso da base calibrata/posa della camera dipende dalla calibrazione (altro lavoro dei collaboratori): una camera mal calibrata sposta la
  presa e il percorso validato non lo sa.

## 9. Controlli prima di ogni sessione

```bash
source scripts/container/robot_env.sh
bash scripts/container/check_all.sh               # oppure check_services / check_calibration / check_robot / check_camera
```

| Controllo | Cosa verifica |
|---|---|
| `services` | Ollama raggiungibile e modello Qwen presente, pesi SAM 3 in cache, server GraspGen raggiungibile, URDF iiwa 7 e Robotiq preparati, `ROS2_workspace` compilato **con FRI 1.16**, kit compilato |
| `calibration` | `data/calibration/camera_intrinsics.yaml` e `handeye_result.yaml` esistono, hanno tutti i valori, errore di riproiezione, fit e **verifica su pose nuove** superati, trasformazione rigida e plausibile, file coerenti tra loro e con la scena |
| `robot` | IP `192.168.10.11` sul PC, `ping 192.168.10.10`, FRI 1.16 installato, driver in ascolto su UDP 30200, `/lbr/joint_states` (frequenza, valori, distanza dai limiti), `/lbr/state` in COMMANDING_ACTIVE, modalità T1/AUT, controller di posizione attivo |
| `camera` | RealSense su USB, topic colore/profondità/CameraInfo (frequenza, risoluzione, codifica), un fotogramma RGB-D (profondità valida, sincronia, rettifica) e, con la calibrazione, CameraInfo + TF base→ottico uguali ai YAML |

Ogni riga è OK / WARN / FAIL con il rimedio; il report va in `data/outputs/checks_<gruppo>.json`; exit code 1 se c'è un FAIL.

## 10. Prima prova consigliata, un gradino alla volta

1. `ping 192.168.10.10` risponde (sezione 4). 2. `source scripts/container/robot_env.sh`, driver acceso, LBRServer in **T1**, `/lbr/state` a 4.
3. `python3 third_party/medrob_iiwa_kit/examples/move_demo.py --dry-run`, poi con `--scale 0.3` tenendo consenso e Start (è il programma del
laboratorio, il più semplice). 4. `fri_stream --dry-run` su un percorso reale. 5. `fri_stream --robot-vmax 0.1` sul percorso, in T1, mano
sul consenso, persona accanto, pinza scarica. 6. Solo dopo: tutta la catena con `--execute-robot`.
