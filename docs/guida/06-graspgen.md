# 6. GraspGen: le prese, e la loro verifica in simulazione

[← 5. Pinza](05-pinza.md) · [indice](README.md)

## A cosa serve

GraspGen (NVIDIA) riceve la **nuvola di punti** della zona di presa e propone molte **prese**: posa 6D della Robotiq 2F-140 più un
punteggio. Lo stadio `simulate` prova poi le prese in PyBullet sul percorso completo con iiwa 7 e Robotiq, controllando IK, limiti
dei giunti e collisioni. Tiene la prima fattibile: è il percorso che lo stadio `robot` può mandare al KUKA.

```
deproject (nuvola nel frame della base) ─► grasp (GraspGen) ─► simulate (PyBullet) ─► robot (FRI)
```

## Dove gira e come si collega

| Cosa | Valore |
|---|---|
| Server | su un PC Linux con **GPU NVIDIA** (Turing/Ampere/Ada/Hopper, driver CUDA 12.1), nel container `ros2project-graspgen` (immagine `ros2project-graspgen:cuda121`, torch 2.1.0) |
| Protocollo | **ZeroMQ** richiesta/risposta, il client **ufficiale** di GraspGen (`grasp_gen/serving/zmq_client.py`): prima i metadati (modello, impronte dei pesi), poi l'inferenza |
| Porta | **5556**, solo su **loopback** (`127.0.0.1`) del PC con la GPU |
| Da un altro PC | tunnel SSH: `ssh -N -L 5556:127.0.0.1:5556 <utente>@<pc-gpu>`, poi la pipeline usa `127.0.0.1:5556` come se fosse locale |
| Modello | submodule `third_party/GraspGen` fissato al commit `2dd8852…`, **non modificato**; checkpoint `graspgen_robotiq_2f_140.yml`; planner `diffusion` |

## File e varianti

| File | Dove si lancia | Funzione | Varianti e opzioni (predefinito) |
|---|---|---|---|
| `scripts/gpu/graspgen_demos.sh` | PC con la GPU | tutto il ciclo di vita del server | `init` submodule · `check-gpu` driver, Docker, passaggio della GPU · `models` scarica checkpoint · `check-models` · `build` immagine CUDA 12.1 · `smoke-gpu` · **`server`** avvia il server con le impronte · `shell` · `demo-pc` / `demo-mesh` / `demo-scene` demo ufficiali. Variabili: `GRASPGEN_PORT` (**5556**), `GRASPGEN_IMAGE`, `GRASPGEN_MODELS` |
| `docker start ros2project-graspgen` | PC con la GPU | riavvia il container del server già creato | — |
| `config/graspgen.yaml` | — | server, inferenza, limiti della nuvola, modello di pinza | vedi la tabella dei parametri |
| `run_pipeline_real.py` | container | stadi `grasp` e `simulate` dentro la catena | `--grasp-backend graspgen\|pca` (**graspgen** nella pipeline reale) · `--graspgen-host` · `--graspgen-port` · `--graspgen-timeout-ms` · `--graspgen-config` · `--stop-after grasp` (si ferma alle prese) · `--simulate-deposit` (simula anche il deposito: serve allo stadio `robot`) · `--sim-grasp-attempts` (**3**) · `--sim-video` · `--evidence-video` |
| `pipeline/graspgen/` | — | client (`client.py`), adattatore (`backend.py`), server con le impronte (`server.py`), import di nuvole (`import_cloud.py`) | `python3 -m pipeline.graspgen.import_cloud --help` |
| `scripts/container/diagnose_graspgen_geometry.py`, `scripts/container/diagnose_graspgen_path.py` | container | diagnosi delle prese (assi, TCP) e del percorso simulato | `--help` |
| `scripts/container/check_services.sh` | container | server GraspGen **raggiungibile** | `--graspgen-host` · `--graspgen-port` |

### Comandi tipici

```bash
# sul PC con la GPU
docker start ros2project-graspgen            # se il container esiste ed è fermo
bash scripts/gpu/graspgen_demos.sh server        # oppure il server in primo piano, con i controlli di integrità
# su un altro PC, in un terminale dedicato
ssh -N -L 5556:127.0.0.1:5556 <utente>@<pc-gpu>
# nel container: catena fino alle prese, senza movimento
python3 run_pipeline_real.py --source ros2 ... --grasp-backend graspgen --stop-after grasp --out-dir data/outputs/lab_$(date +%Y%m%d_%H%M%S)
```

## Parametri scelti e perché

| Parametro (`config/graspgen.yaml`) | Valore | Perché |
|---|---|---|
| `server.host` | **127.0.0.1** | il server non è esposto sulla rete: ci si arriva solo dal PC stesso o col tunnel SSH |
| `server.timeout_ms` | **60000**, senza nuovi tentativi | il client ufficiale aspetterebbe all'infinito; meglio fallire in modo chiaro (`FAILED`, codice 1) |
| `server.require_provenance` | **true** | il server deve dichiarare commit e impronte dei pesi: si sa sempre quale modello ha prodotto le prese |
| `inference.num_grasps` / `topk_num_grasps` | **200** / **100** | molte proposte, perché la simulazione ne scarta una parte (IK, collisioni) |
| `inference.min_grasps` / `max_tries` | **40** / **6** | se le prese sono poche, si ritenta fino a 6 volte |
| `input.min_points` | **21** | il filtro dei punti isolati di GraspGen usa 20 vicini |
| `input.max_points` | **4096** | quel filtro usa memoria O(N²): oltre, la GPU si satura |
| `input.seed` | **42** | campionamento deterministico: stessa nuvola, stesse prese |
| `input.units` | **m** | il PLY non porta le unità: nessun fattore di scala automatico |
| planner | **diffusion** | quello del checkpoint ufficiale per la 2F-140 |
| Nessun ripiego su PCA | — | con `--grasp-backend graspgen` un errore ferma lo stadio: non si muove mai il robot su una presa calcolata in un altro modo |
| `--sim-grasp-attempts` | **3** | se la simulazione scarta tutte le prese di un lotto, chiede a GraspGen un nuovo lotto indipendente, fino a 3 volte |

## Verifica

```bash
bash scripts/gpu/graspgen_demos.sh check-gpu                 # sul PC con la GPU, la prima volta
bash scripts/container/check_services.sh --llm-model qwen3.5:4b    # nel container: riga "GraspGen: server"
```

Nella cartella della prova: `grasp_graspgen.json` (prese e punteggi), poi il percorso simulato
`simulation/graspgen_sim_joint_path.npz` e, con `--sim-video`, il video di PyBullet.

## Problemi visti e rimedi

| Sintomo | Causa | Rimedio |
|---|---|---|
| `GraspGen: server` FAIL, connessione rifiutata | server spento o tunnel SSH chiuso | `docker start ros2project-graspgen` / `graspgen_demos.sh server` sul PC con la GPU; riaprire il tunnel |
| timeout dopo 60 s | prima inferenza lenta o GPU occupata | rilanciare; `--graspgen-timeout-ms` più alto. Il lavoro sulla GPU può finire anche dopo il timeout del client |
| poche prese o nessuna | nuvola troppo piccola o rumorosa (maschera tagliata, profondità mancante) | guardare `real_refined_overlay.png` e il `.ply`; luce e distanza della camera |
| nessuna presa fattibile in `simulate` | le prese esistono ma IK, limiti o collisioni le escludono | `diagnose_graspgen_path.py`; più lotti di prese (`--sim-grasp-attempts`) |
| GPU Blackwell (serie RTX 50) | il profilo CUDA 12.1 non la supporta | serve un profilo CUDA 12.8+ da verificare a parte (`check-gpu` lo segnala) |

## Stato

Client, adattatore e gestione degli errori (server assente, timeout, errori GPU) provati con un server finto
([docs/graspgen-verification.md](../graspgen-verification.md), 8 novembre). Il server sulla GPU e la catena con camera, robot e
GraspGen veri insieme sono ancora da verificare ([README](../../README.md#7-cosa-è-verificato-e-cosa-no)).
