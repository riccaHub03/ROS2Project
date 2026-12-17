# 4. KUKA LBR iiwa 7: rete, FRI, modalità e movimento

[← 3. SAM 3](03-sam3.md) · [indice](README.md) · [5. Pinza →](05-pinza.md)

## A cosa serve

Il robot fa due cose per la pipeline:
- **dice dove si trova:** angoli dei giunti e TF base → flangia, servono alla calibrazione mano-occhio e a ogni cattura;
- **esegue il percorso validato** in PyBullet: stadio `robot`, con conferma `MOVE`.

## Dove gira e come si collega

```
programma ROS 2 ──/lbr/command/joint_position (100 Hz)──► driver lbr_fri_ros2 ──FRI 1.16, UDP 30200, ogni 10 ms──►
controller KUKA (app LBRServer sulla smartPAD) ──► robot
               ◄── /lbr/joint_states, /lbr/state (sessione FRI, modalità T1/T2/AUT), TF lbr_link_0 → lbr_link_ee
```

| Cosa | Valore | Perché |
|---|---|---|
| Cavo | Ethernet nella porta **X66** del controller | X66 è la porta del controller riservata a FRI; il KUKA non ha una porta USB di comando |
| Indirizzi | controller **192.168.10.10**, PC **192.168.10.11/24**, **nessun gateway** | il controller manda i pacchetti FRI solo all'IP scritto nei dialoghi di LBRServer |
| Protocollo | **FRI 1.16** su **UDP 30200**, un pacchetto ogni **10 ms** in ciascun verso | FRI è tempo reale: niente ponti TCP in mezzo, la scheda con l'IP deve stare dove gira il driver |
| Driver | lbr-stack (`lbr_fri_ros2_stack` humble-v2.2.3, `fri` ramo 1.16) nel container, `ROS_DOMAIN_ID=30` | la versione FRI del driver deve essere quella del controller: 1.15 e 1.16 non si parlano |

### Rete: dove deve comparire 192.168.10.11

Il container usa `--network host`, quindi vede le schede della WSL o del Linux nativo. L'IP deve stare **lì**, non solo in Windows.

| PC | Come | Dettagli |
|---|---|---|
| **Ubuntu nativo** (laboratorio) | scheda Ethernet con IP fisso | `sudo ip addr add 192.168.10.11/24 dev <scheda>`; se `ufw` è attivo: `sudo ufw allow in from 192.168.10.10 to any port 30200 proto udp` |
| **Windows + WSL, Via A** | adattatore **USB-Ethernet** passato alla WSL | PowerShell amministratore: `usbipd bind --busid <id>`, `usbipd attach --wsl --busid <id>`; nella WSL `sudo ip addr add 192.168.10.11/24 dev <ethX> && sudo ip link set <ethX> up`. Chip supportati dal kernel della WSL: ASIX (AX88179/AX88772), CDC-ECM/NCM, Realtek in modo ECM; **non** Realtek RTL8152/8153 nativi |
| **Windows + WSL, Via B** | scheda del PC + rete WSL **mirrored** | `C:\Users\<utente>\.wslconfig` con `[wsl2]` e `networkingMode=mirrored`, poi `wsl --shutdown`; IP fisso 192.168.10.11 sulla scheda Ethernet di Windows; firewall Hyper-V aperto per UDP 30200 |

Con la rete WSL **NAT** (quella predefinita) e l'IP solo su Windows, i pacchetti del controller si fermano a Windows e il driver
non li riceve mai. È uno dei modi di ottenere l'errore della foto qui sotto. Dettagli in [docs/robot-reale-fri.md](../robot-reale-fri.md).

## Avvio: sempre driver prima, LBRServer dopo

1. Collegamento: `python3 scripts/check_connections.py robot` (WSL o host) e `ping 192.168.10.10`.
2. Driver, nel container: `source scripts/robot_env.sh` e poi
   `ros2 launch lbr_bringup hardware.launch.py ctrl:=lbr_joint_position_command_controller model:=iiwa7`.
   Stampa `Awaiting robot heartbeat` finché LBRServer non parte.
3. smartPAD: Applicazioni → **LBRServer**; nei dialoghi **10** (ms), **192.168.10.11**, **POSITION_CONTROL**, **POSITION**.
   T1: tieni consenso e Start; AUT: Start una volta.
4. Controllo: `bash scripts/check_robot.sh` oppure `ros2 topic echo --once /lbr/state` (`session_state: 4` = COMMANDING_ACTIVE).

**Regola d'oro.** Quando LBRServer si ferma (fine prova, errore, consenso rilasciato in T1, riavvio della smartPAD) il driver
**non** esce: resta in uno stato vecchio e continua a pubblicare l'ultimo stato dei giunti. Prima di riavviare LBRServer:
**Ctrl-C sul driver, di nuovo `ros2 launch …`, poi LBRServer.** Un solo driver alla volta (porta 30200).

## Modalità T1, T2, AUT

Il driver pubblica `/lbr/joint_states` e la TF della flangia **solo con la sessione FRI in COMMANDING_ACTIVE**.
- **T1** (manuale ridotta): la sessione è attiva solo finché **consenso e Start sono premuti**. Rilasciandoli si ferma tutto, ed è
  il modo sicuro di fermarsi.
- **AUT** (automatico): Start una volta, poi la sessione resta attiva **senza nessuno sui tasti**. Nessuno a portata del braccio,
  arresto di emergenza in mano.
- **T2**: manuale ad alta velocità, **non usata**. Lo stadio `robot` la tratta come T1.

Quindi anche i programmi che **non muovono** il robot, ma leggono la sua posa, in T1 funzionano solo **con i tasti premuti**.
È la differenza che in laboratorio ha fatto sembrare alcuni file "solo T1" e altri "solo AUT":

| Programma | Cosa fa col robot | In T1 | In AUT |
|---|---|---|---|
| `scripts/check_robot.sh` | legge stato e giunti | tenere consenso e Start **durante il controllo** (2 s), altrimenti FAIL "sessione FRI" | funziona; segnala un WARN "modalità AUT" |
| `third_party/iiwa_d456_calibration` (`handeye_collect.py`, `handeye_verify.py`, procedura guidata) | **muove** il robot sulle pose pianificate e legge la TF della flangia | ok tenendo i tasti | con `--aut`: `y` + conto alla rovescia di 3 s **a ogni** movimento; la procedura guidata è pensata per una persona in AUT |
| `scripts/calibrate_hand_eye.py collect` | legge la TF della flangia a ogni scatto | tenere i tasti **a ogni scatto**; per spostare il braccio vedi [2. Camera](02-camera-realsense.md#la-mano-occhio-e-le-modalità-del-robot) | funziona senza opzioni; il braccio si sposta con la finestra cartesiana |
| `run_pipeline_real.py --source ros2` (cattura con `--ee-frame` o `--handeye-yaml`) | legge la TF alla cattura | tenere i tasti durante la cattura | funziona |
| `run_pipeline_real.py --execute-robot` / `python3 -m pipeline.real.fri_stream` | **muove** (percorso validato) | ok: scrivere `MOVE`, tenere i tasti fino a "done" | **rifiuta** senza `--robot-aut` (pipeline) / `--aut` (fri_stream); con l'opzione: `MOVE` + conto alla rovescia di 3 s |
| `third_party/medrob_iiwa_kit/examples/move_demo.py` | **muove** (programma di prova) | ok; `--yes` salta la domanda | **rifiuta** senza `--aut`; con `--aut`: `y` + 3 s |
| mirror (`bash scripts/robot_tmux.sh`) | **muove**: il robot segue il twin quando è armato | ok tenendo i tasti | ok: Start una volta, poi si arma con `Space` |
| `ros2 run medrob_lab_demos cartesian_jog` | **muove** (jog cartesiano via FRI) | ok tenendo i tasti | chiede **conferma** prima di passare al controller cartesiano |
| `third_party/medrob_iiwa_kit/scripts/mirror_demo_auto.py` | **muove** (demo da una persona) | pensato per T1, con due mani sulla smartPAD | non previsto |

## File e varianti

| File | Dove si lancia | Funzione | Varianti e opzioni (predefinito) |
|---|---|---|---|
| `scripts/check_connections.py robot` | WSL o host (anche container) | **collegamento**: rete WSL (NAT/mirrored), IP 192.168.10.11 e cavo, schede di Windows, adattatori USB in `usbipd`, firewall Hyper-V, `ping` del controller, porta 30200 | `--robot-ip` · `--pc-ip` |
| `scripts/check_connections.py fri-listen` | dove dovrebbe girare il driver, **driver spento** | ascolta i pacchetti FRI del controller mentre si avvia LBRServer: dimostra che rete e firewall li lasciano passare | `--seconds` (**30**) |
| `scripts/ros2_setup.sh` | container, una volta (10–20 min) | clona e compila lbr-stack **FRI 1.16** in `ROS2_workspace/` e il kit del laboratorio | `JOBS=2` meno compilazioni in parallelo · `SKIP_ROSDEP=1` |
| `scripts/robot_env.sh` | container, **in ogni terminale** (`source`) | carica ROS 2 Humble, lbr-stack, kit, profilo DDS e `ROS_DOMAIN_ID=30` | `LBR_WS=…` per un altro workspace; `ROS_DOMAIN_ID` già impostato viene rispettato |
| `ros2 launch lbr_bringup hardware.launch.py` | container | **driver** FRI del robot | `ctrl:=lbr_joint_position_command_controller` (comandi di posizione; `twist_controller` lo attiva la finestra cartesiana) · `model:=iiwa7` |
| `scripts/robot_tmux.sh` | container | apre in tmux driver (R, dominio 30), finestra del mirror + twin (S, dominio 87), nodo mirror (M) | si stacca con Ctrl-b d; `tmux kill-session -t medrob` ferma tutto; log in `logs/medrob_<data>/` |
| LBRServer | smartPAD | applicazione Java che apre la sessione FRI | **10** ms · **192.168.10.11** · **POSITION_CONTROL** · **POSITION** |
| `scripts/check_robot.sh` | container | IP, ping, versione FRI installata, porta 30200, `/lbr/joint_states` (frequenza, distanza dai limiti), `/lbr/state` (sessione, modalità), controller di posizione attivo | `--duration` (**2 s**) · `--robot-ip` · `--pc-ip` |
| `examples/move_demo.py` (kit) | container | il programma di movimento più semplice del laboratorio | `--dry-run` · `--scale 0.3` (ampiezza ridotta) · `--yes` (solo T1) · `--aut` |
| `cartesian_jog`, `mirror_view`, `sim_to_real_mirror`, `twin_program` (kit) | container | finestra cartesiana, mirror col twin, programmi JSON in `programs/` | [mirror](../../third_party/medrob_iiwa_kit/docs/mirror.md), [jog cartesiano](../../third_party/medrob_iiwa_kit/docs/cartesian_jog.md), [promemoria del kit](../../third_party/medrob_iiwa_kit/CHEATSHEET.md) |
| `pipeline/real/fri_stream.py` | container: `python3 -m pipeline.real.fri_stream` | esegue un percorso già validato (`graspgen_sim_joint_path.npz`) | `--path FILE` · `--dry-run` · `--vmax` (**0,2 rad/s**, massimo 0,3) · `--aut` · `--wait` (**120 s** di attesa di COMMANDING_ACTIVE) · `--mock-hardware` (solo hardware finto: senza `/lbr/state` altrimenti rifiuta) |
| `run_pipeline_real.py` | container | stadio `robot` in coda alla catena | `--execute-robot` · `--robot-dry-run` · `--robot-vmax` (**0,2**) · `--robot-aut` · `--from-stage robot --stop-after robot --out-dir <prova>` per ripartire da una prova già simulata; richiede `--simulate-deposit` |

## Parametri scelti e perché

| Parametro | Valore | Perché |
|---|---|---|
| Ciclo FRI | **10 ms**, ReceiveMultiplier 1 | il ciclo di lbr-stack e del kit; comandi a 100 Hz |
| `ROS_DOMAIN_ID` | **30** (robot reale), 87 (twin del mirror) | driver, camera e pipeline devono stare nello stesso dominio per leggere insieme immagini e TF; il twin resta separato e non può comandare il robot per sbaglio |
| Controller | `lbr_joint_position_command_controller` | la pipeline manda angoli dei giunti già validati in PyBullet |
| Velocità massima | **0,2 rad/s** per giunto (massimo 0,3) | la regola del kit: piccoli passi; il percorso si rallenta tutto insieme, la geometria validata non cambia |
| Errore di inseguimento | **0,08 rad** | oltre, comando e misura non si corrispondono più: si smette di inviare e il robot resta fermo |
| Partenza | entro **0,03 rad** dalla posa misurata; altrimenti avvicinamento automatico fino a **0,35 rad** | il controller tiene l'ultimo comando ricevuto: partire da lontano farebbe saltare il robot |
| Margine dai limiti | **10°** | il kit e il mirror rifiutano a 5°; la pipeline tiene più margine |
| Conferma | scrivere **`MOVE`** (non esiste `--yes`) | nessun movimento per un Invio dato per abitudine |
| Prima prova | **T1**, `--robot-vmax 0.1`, persona sull'arresto, pinza scarica | lo dice il kit e lo ripete la pipeline |

## Verifica, un livello alla volta

```bash
python3 scripts/check_connections.py robot          # 1. cavo, IP, rete WSL, firewall, ping (WSL o host)
python3 scripts/check_connections.py fri-listen     # 2. driver SPENTO: avvia LBRServer e guarda se arrivano i pacchetti FRI
source scripts/robot_env.sh                          # 3. nel container: driver, poi LBRServer, poi
bash scripts/check_robot.sh                          #    versione FRI, giunti, sessione, modalità (in T1: tasti premuti)
python3 third_party/medrob_iiwa_kit/examples/move_demo.py --dry-run   # 4. poi --scale 0.3 in T1
```

## Problemi visti e rimedi

### L'errore della smartPAD del 3 dicembre

| Ora | Messaggio | Significato |
|---|---|---|
| 9:37:35 | `Client command mode set to: POSITION` · `Creating FRI connection to 192.168.10.11` · `SendPeriod: 10ms \| ReceiveMultiplier: 1` | LBRServer è partito con i parametri giusti e manda pacchetti al PC |
| 9:37:45 | `Timeout before FRI connection quality reached GOOD or EXCELLENT` | in 10 s il controller **non ha ricevuto risposte valide** dal driver su 192.168.10.11:30200 |
| 9:37:47 | `Wrong FRI session state 'Idle' in set up phase of FRI motion. Possible connection problem (ERROR_FRI_CMD_WRONG_STATE_TUNING)` · `Disposing FRI session` | la sessione è rimasta IDLE, quindi il movimento FRI non si è aperto e l'applicazione si è chiusa |

Cause possibili e come distinguerle:

| Causa | Come si riconosce | Rimedio |
|---|---|---|
| i pacchetti non arrivano al driver (IP solo su Windows con WSL NAT, firewall, cavo, IP sbagliato nel dialogo) | `check_connections.py robot` dà FAIL; `fri-listen` non vede pacchetti | sistemare rete o firewall (sezione Rete) |
| driver spento o avviato **dopo** LBRServer | nessuna riga `Awaiting robot heartbeat` prima di avviare LBRServer | driver prima, LBRServer dopo |
| driver rimasto nello **stato vecchio** di una sessione precedente | era già acceso da una prova prima; `fri-listen` (a driver spento) vede i pacchetti | Ctrl-C sul driver, riavviarlo, poi LBRServer |
| versione FRI diversa | `check_robot.sh`: "driver: versione FRI" FAIL | `bash scripts/ros2_setup.sh` (porta a 1.16) |
| risposte in ritardo (PC carico, macchina virtuale) | `fri-listen` vede i pacchetti, il driver li riceve, ma la qualità non arriva a GOOD | **da verificare**: chiudere i programmi pesanti, provare sul PC Ubuntu del laboratorio |

### Altri sintomi

| Sintomo | Causa | Rimedio |
|---|---|---|
| il driver stampa `Awaiting robot heartbeat` per sempre | firewall, IP sbagliato, LBRServer non avviato | `fri-listen`, regola del firewall, IP nel dialogo = 192.168.10.11 |
| il robot si collega (`COMMANDING_ACTIVE` nel log del driver) ma `/lbr/joint_states` non arriva; nel log `process has died` per gli spawner di `joint_state_broadcaster` e `lbr_joint_position_command_controller`; errori rossi `RTPS_TRANSPORT_SHM` | container creato **senza `--ipc host`** (il vecchio `container_ROS2_v3`): `/dev/shm` di 64 MB, il profilo DDS del kit ne vuole 16 per processo e i nodi non si parlano | usare il container del progetto: `bash scripts/docker_shell.sh` ([installazione, §6](../installazione.md#6-dal-vecchio-container-al-nuovo)). `robot_env.sh` e `check_robot.sh` ora lo segnalano (`DDS: memoria condivisa`) |
| la scheda Ethernet di Windows risulta `Disconnected`, eth0 della WSL `DOWN` | cavo sfilato dal PC o dalla X66 | cavo **direttamente** nella porta Ethernet del portatile, senza adattatori; `check_connections.py robot` mostra lo stato della scheda di Windows |
| cavo in un adattatore USB-Ethernet e nessuna scheda nuova in Windows | adattatore non riconosciuto (driver, porta, adattatore guasto) | tornare alla porta integrata, già configurata; un adattatore nuovo va configurato da capo (IP fisso) |
| in T1 la connessione cade dopo pochi secondi | consenso o Start rilasciati (T1 è "uomo presente") | tenerli premuti per tutta la sessione, poi riavviare driver → LBRServer |
| `UDP port 30200 is already in use` | un altro driver è acceso | Ctrl-C nel suo terminale (`tmux kill-session -t medrob` se è nel tmux) |
| un programma non muove nulla e si ferma per errore di inseguimento | è attivo il controller cartesiano (dopo la finestra cartesiana) | nella finestra: "Back to joint position" |
| il mirror rifiuta di armarsi | un giunto a meno di 5° dal limite | allontanarlo in T1 |
| lo stadio `robot` dice "the robot is in AUT" | AUT senza opzione esplicita | T1, oppure `--robot-aut` consapevolmente |
| `/lbr/state` mostra un'ora del 2017 | orologio del controller non impostato | innocuo |

## Stato

- lbr-stack FRI 1.16 compilato nel container; `move_demo.py` e lo stadio `robot` provati sull'hardware finto di lbr-stack.
- 3 dicembre 2026: prima sessione sul robot del laboratorio, con problemi di collegamento e con le modalità T1/AUT (questa guida
  e `check_connections.py` nascono da lì).
- 16 dicembre 2026, portatile Windows + WSL: applicata la **Via B** (rete mirrored, IP fisso sulla scheda integrata, firewall
  Hyper-V e regola UDP 30200). `fri-listen`: 100 pacchetti/s da 192.168.10.10; driver + LBRServer in T1: `check_robot.sh` senza
  FAIL (COMMANDING_ACTIVE, giunti a 100 Hz). Nel vecchio container, alla prova successiva in AUT, due spawner del driver sono morti
  per la memoria condivisa (vedi sopra): nessun movimento eseguito. Il nuovo container (`surgical_ros2`, `--ipc host`) è creato e
  il workspace ricompilato; con l'hardware finto tutti i controller sono attivi e i giunti arrivano a 100 Hz. **Da rifare in
  laboratorio:** `check_robot.sh` e `move_demo.py --scale 0.3` sul robot vero nel nuovo container.
- Su un PC Ubuntu nativo (con Docker) la stessa catena, la camera e la calibrazione mano-occhio del laboratorio hanno funzionato:
  i problemi del portatile vengono dal tratto Windows → WSL → container, non dal codice.
