# 5. Pinza Robotiq 2F-140

[← 4. KUKA](04-kuka.md) · [indice](README.md) · [6. GraspGen →](06-graspgen.md)

## A cosa serve

La Robotiq 2F-140 montata sulla flangia afferra lo strumento. **Oggi la pipeline non la comanda.** Il software la conosce in tre
punti: GraspGen calcola le prese per **questa** pinza, PyBullet la usa per controllare collisioni e movimento, e lo stadio `robot` si
ferma a ogni fase della pinza e chiede all'operatore di aprirla o chiuderla.

## Dove gira e come si collega

| Cosa | Stato |
|---|---|
| Comando della pinza reale | **non integrato**: nessun file del progetto le manda comandi. Il topic `/lbr/gripper/command` in `config/surgical_environment.yaml` (`gripper_topic`) è dichiarato ma **nessun codice lo usa** |
| Durante lo stadio `robot` | il percorso si ferma a ogni fase della pinza; l'operatore la aziona (pannello o software Robotiq) e preme **Invio** |
| Nel software | modello `robotiq_2f_140` in GraspGen; mesh ufficiali Robotiq in PyBullet |

Le fasi del percorso, in ordine: Avvicinamento → **apri** → Discesa → Chiusura pinza → **chiudi** → Sollevamento → Trasferimento →
Deposito → Apertura pinza → **apri** → Risalita → Rientro.

## File e varianti

| File | Dove si lancia | Funzione | Varianti e opzioni (predefinito) |
|---|---|---|---|
| `scripts/container/prepare_robotiq_description.py` | container (lo chiama `python3 -m pipeline.prepare_assets`) | espande lo Xacro **ufficiale** Robotiq (revisione fissata `5b7f918…`) in un URDF per PyBullet; sorgenti e licenze restano in `data/external/robotiq-ros` | nessuna; solo preparazione dei file, niente fisica |
| `pipeline/sim/gripper_geometry.py` | — | convenzioni del TCP: profilo `robotiq_2f_140_official_meshes`, TCP a **0,195 m** dalla flangia, apertura 0,136 m | — |
| `config/graspgen.yaml`, blocco `robot` | — | modello di pinza per GraspGen e trasformazione base pinza → TCP | `gripper: robotiq_2f_140` · `T_gripper_tcp` (0,195 m lungo z) · `tcp_transform_verified: false` · `motion_enabled: false` |
| `pipeline/real/fri_stream.py` | container | le pause per la pinza (`GRIPPER_AFTER`) | non si saltano: ogni fase con la pinza aspetta Invio |
| `pipeline/real/robot_profile.py` | — | dichiara cosa è verificato del montaggio | `flange_gripper_mount_calibrated: false` |

## Parametri scelti e perché

| Parametro | Valore | Perché |
|---|---|---|
| Modello | Robotiq **2F-140** | è la pinza del laboratorio, e GraspGen ha un checkpoint addestrato proprio per lei (`graspgen_robotiq_2f_140.yml`) |
| TCP | **0,195 m** lungo l'asse della flangia | valore **nominale** dalla geometria Robotiq, non misurato sul nostro montaggio |
| Mesh in simulazione | quelle **ufficiali** Robotiq (revisione fissata) | le collisioni di PyBullet devono avere la forma vera delle dita, non scatole approssimate |
| Pinza azionata a mano | pause con Invio | finché il comando automatico non è integrato e provato, l'operatore vede ogni chiusura |

## Verifica

```bash
bash scripts/container/check_services.sh               # riga "URDF iiwa 7 / Robotiq" preparati
python3 -m pipeline.real.fri_stream --path data/outputs/<prova>/simulation/graspgen_sim_joint_path.npz --dry-run
                                             # il piano stampa dove si fermerà per la pinza
```

## Problemi e limiti noti

| Limite | Conseguenza | Cosa serve |
|---|---|---|
| montaggio sulla flangia **non calibrato** | la presa reale può essere spostata di qualche millimetro rispetto a quella simulata | misurare il montaggio (offset e rotazione) e aggiornare `T_gripper_tcp` con `tcp_transform_verified: true` |
| TCP nominale 0,195 m | stesso effetto, lungo l'asse di avvicinamento | come sopra |
| nessun comando automatico | ogni presa richiede l'operatore | decidere come collegarla (software Robotiq via USB del PC, oppure I/O del controller KUKA) e scrivere il nodo che pubblica su `/lbr/gripper/command`. **Da progettare**: non c'è ancora codice |
| `motion_enabled: false`, `compatibility_verified: false` in `graspgen.yaml` | il progetto non dichiara la pinza "validata per il movimento" | sono dichiarazioni volute: si cambiano solo con le misure in mano |

## Stato

Modello e mesh usati in GraspGen e in PyBullet. Pinza reale azionata a mano durante lo stadio `robot`. Comando automatico,
calibrazione del montaggio e del TCP da fare.
