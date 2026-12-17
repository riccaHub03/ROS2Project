# Pipeline real da clip RGB-D, refine LLM e video delle evidenze

Esecuzione del 30 novembre 2026, ora locale Europe/Rome. Base del codice: commit
`fc535742aebd301f390e7e27bac2aaaf94630ca0`. Le modifiche descritte qui sono locali.

## Dati e perimetro della prova

La sorgente è `execution/clip/`, già presente nella repo: coppie colore/profondità,
`camera.yaml` e `frames.json`. Per questa operazione di presa viene elaborato il
**frame 300**, non l'intera sequenza di 617 frame. Un task di pick-and-place parte
da una singola osservazione RGB-D. Non viene ricostruita una traiettoria umana
osservata nella clip: il robot simulato pianifica la presa e il deposito.

Il controllo numerico in `data/outputs/real_refine_e2e_20261130/clip_checks.json`
ha contato 617 immagini colore e 617 profondità, verificato l'identità esatta del
ritaglio RGB e misurato errore massimo 0.0 m tra la profondità salvata e il
ritaglio originale moltiplicato per 0.001. Non verifica la calibrazione fisica.

I parametri riprendono la prova documentata in `docs/prova_clip_simulazione.md`:

| Parametro | Valore usato |
|---|---|
| Colore | `execution/clip/color_000300.png` |
| Profondità | `execution/clip/depth_000300.png` |
| Ritaglio identico RGB-D | x=550, y=195, larghezza=400, altezza=300 pixel |
| Scala profondità | **assunta**, 0.001 m/unità |
| Intrinseche del ritaglio | fx=647.0325927734375, fy=646.21875, cx=96.2774658203125, cy=183.82952880859375 |
| Istruzione | `Pick the surgical scissors from tray 2 and place them in tray 1.` |
| Target testuale | `surgical scissors`, keyword `scissors` |
| Trasferimento richiesto | `tray_2` → `tray_1` |

SAM 3 seleziona lo strumento ad anelli sulla destra del ritaglio. Il nome
`surgical scissors` è il bersaglio testuale richiesto e restituito dal planner;
la prova non certifica l'identità clinica dello strumento fotografato.

## Catena eseguita

```text
Istruzione + prompt di sistema
    → Qwen 2.5 3B / Ollama: piano JSON
    → capture real, source=clip: RGB + profondità metrica + intrinseche
    → SAM 3: maschera dello strumento richiesto
    → Qwen 3.5 4B / Ollama: revisione visiva, due voti con asse invertito
    → geometria della repo: correzione delle etichette handle/grasp/blade
    → maschera della sola zona grasp
    → deproject: nuvola 3D dei pixel mantenuti
    → GraspGen ufficiale: generatore diffusion + discriminatore Robotiq 2F-140
    → adattatore clip: stessa trasformazione rigida a nuvola e candidati
    → ricerca geometrica + IK + collisioni campionate + traiettoria completa
    → KUKA iiwa 7 + Robotiq 2F-140 in PyBullet: presa e deposito ideali
    → video originale del moto + video delle evidenze
```

Il refine usa le regole originali `config/segmentation_rules.md`, senza cambiare
i limiti geometrici o le decisioni del nuovo commit. Divide lo strumento in dieci
fette, riceve le etichette del modello e trova la suddivisione coerente più
vicina. Gli hash della maschera e dell'immagine collegano il risultato alla
stessa acquisizione. `deproject` conserva il controllo di questa provenienza.
Non viene usato `--no-refine`, né un planner deterministico, né il backend PCA
al posto di GraspGen.

## Ambiente e servizi

- Python della repo: `.venv/bin/python`.
- SAM 3: checkpoint già presente in `data/external/sam3-prepared`, eseguito su CUDA.
- Ollama locale: `.local/ollama/bin/ollama`, servizio avviato con
  `bash scripts/pc/run_ollama.sh`. Lo script mantiene l'LLM su CPU e libera il modello
  dopo l'inferenza per lasciare la GPU a SAM 3 e GraspGen.
- All'inizio era disponibile soltanto `qwen2.5:3b`. Per il refine visivo è stato
  richiesto il download di `qwen3.5:4b` nello stesso archivio locale del progetto.
- GraspGen: immagine Docker già presente `ros2project-graspgen:cuda121`, avviata
  con `bash scripts/gpu/graspgen_demos.sh server`; porta 5556 sul solo loopback.
- Codice GraspGen verificato dal wrapper: revisione
  `2dd8852e1be60f5f9d277fafcc621835cdf59110`, planner `diffusion`, generatore e
  discriminatore `robotiq_2f_140` con backbone PointNet.
- Robot e pinza: asset già predisposti in `data/external/iiwa7-prepared` e
  `data/external/robotiq-prepared`; nessun modello robot sostitutivo.
- Video: `ffmpeg`, `ffprobe`, Pillow e NumPy. Il nuovo renderer non richiede OpenCV.

## Modifiche realizzate in questa sessione

| File | Modifica e motivo |
|---|---|
| `pipeline/plan.py` | Una funzione condivisa costruisce il payload effettivo; lo stesso payload viene salvato in `plan_prompt.json` prima della chiamata Ollama. Le risposte testuali integrali sono in `plan_responses.json`. Il contenuto del prompt resta quello originale della repo. |
| `pipeline/real/refine.py` | Stesso principio per l'API nativa Ollama: salva richiesta completa con schema JSON, opzioni, testo e immagine base64; salva anche la vista PNG e la risposta integrale di ciascun voto. Gli artefatti sono registrati prima di validare la risposta e restano disponibili se il modello rifiuta la maschera. |
| `pipeline/real/pipeline.py` | Aggiunge `--evidence-video` e lo stadio finale `video`. L'opzione richiede sorgente clip, simulazione e refine con due voti; abilita anche la registrazione PyBullet. |
| `pipeline/real/evidence_video.py` | Nuovo renderer dalle evidenze salvate. Mostra istruzione, frame originale e ritaglio, prompt completi del planner, SAM 3, entrambi i prompt e le risposte del refine, zona applicata, tutti i candidati di ogni batch, correzione geometrica della presa scelta, filmato PyBullet ed esito. Produce un manifest con capitoli, timeline dei candidati e SHA-256 dei file sorgente. |
| `scripts/container/test_clip_sim.py` | Corregge la costruzione del piccolo involucro convesso: SciPy ConvexHull sulle coordinate normalizzate, facce applicate ai vertici originali senza il filtro automatico di Trimesh, normali coerenti. Nessuna estrusione, punto aggiunto o modifica della scala metrica. Restano i controlli di volume e dimensione minima. |
| `tests/test_real_evidence.py` | Verifica corrispondenza richiesta inviata/salvata, conservazione delle immagini e dei prompt anche in caso di rifiuto, vincoli CLI e distinzione scartato/scelto/non verificato. Controlla che ogni frame del filmato sorgente venga mantenuto. Le immagini e le pose sintetiche dei test non sono risultati dell'esecuzione. |
| `tests/test_clip_sim.py` | Aggiunge la verifica che il piccolo hull sia chiuso, abbia il volume geometrico atteso e usi soltanto vertici osservati, senza alterarne le dimensioni. |
| Questo documento | Registra dati, comandi, modifiche, errori osservati e risultati verificati. |

Il video dei candidati visualizza **le pose originali GraspGen**, ordinate per
punteggio, come linee nominali della pinza sopra la nuvola effettiva. Non è una
sequenza di movimenti robot eseguiti. Il verdetto viene letto dai report del
pianificatore: scartato con motivo, scelto, oppure non verificato. La ricerca può
fermarsi alla prima traiettoria ammessa: i candidati successivi non vengono
presentati come fallimenti. La correzione geometrica della presa scelta viene
mostrata separatamente; il punteggio originale non viene attribuito a una nuova
valutazione del modello.

I prompt sono paginati integralmente nel video; le immagini inviate al refine
sono mostrate accanto alle risposte. I JSON mantengono inoltre schema di risposta,
opzioni e immagini base64, che non hanno senso stampare come testo nel video.
Il video è montato dagli artefatti dopo l'esecuzione; la durata dei cartelli e dei
candidati serve alla lettura e non rappresenta i tempi di inferenza. Il segmento
PyBullet conserva frame e velocità originali a 10 FPS.

## Comando riproducibile

Da root della repo, con Ollama e GraspGen avviati e i modelli disponibili:

```bash
MPLCONFIGDIR=/tmp/ros2project-mpl OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 \
PYTHONUNBUFFERED=1 .venv/bin/python run_pipeline_real.py \
  --source clip --clip-dir execution/clip --frame-index 300 \
  --depth-scale 0.001 --crop 550 195 400 300 \
  --instruction 'Pick the surgical scissors from tray 2 and place them in tray 1.' \
  --require-llm --expected-keyword scissors \
  --llm-model qwen2.5:3b --refine-model qwen3.5:4b \
  --ollama-url http://127.0.0.1:11434/v1/chat/completions \
  --llm-timeout 120 --refine-timeout 300 \
  --sam3-model data/external/sam3-prepared --sam3-device cuda \
  --graspgen-config config/graspgen_simulation.yaml \
  --simulate-deposit --sim-omit-return --sim-grasp-attempts 3 \
  --evidence-video --out-dir data/outputs/NUOVA_CARTELLA
```

La root usata su questo PC è
`/home/alice/Desktop/ROS2Project/ROS2Project`. Per predisporre il modello visivo,
con il servizio Ollama locale già in ascolto, il comando eseguito è stato:

```bash
OLLAMA_HOST=127.0.0.1:11434 .local/ollama/bin/ollama pull qwen3.5:4b
```

La cartella deve essere nuova. `--sim-omit-return` omette solo il ritorno
facoltativo alla posa di parcheggio dopo l'allontanamento verificato dal deposito;
non elimina avvicinamento, presa, sollevamento, trasferimento o rilascio. Ogni
batch GraspGen contiene fino a 200 pose; batch diversi sono inferenze indipendenti.
GraspGen è stocastico: una nuova esecuzione può produrre candidati e selezioni
diversi e non garantisce lo stesso esito della presente prova.

Per ricreare solo il video dopo una simulazione già completata con i nuovi prompt
salvati, scegliere un nome di output nuovo:

```bash
.venv/bin/python -m pipeline.real.evidence_video \
  --run-dir data/outputs/CARTELLA_RUN \
  --output data/outputs/CARTELLA_RUN/evidenze_nuove.mp4
```

## Registro delle esecuzioni e risultati

La cartella di lavoro di questa sessione è
`data/outputs/real_refine_e2e_20261130/`. I risultati storici già presenti nella
repo non sono stati modificati o presentati come nuove inferenze.

1. `run_01.log`: il primo avvio si è fermato durante l'import del nuovo renderer,
   prima di qualsiasi inferenza, perché OpenCV non era installato in `.venv`.
   Il renderer è stato corretto per leggere il filmato tramite ffmpeg/ffprobe,
   eliminando la dipendenza aggiuntiva. Non è un fallimento di LLM, SAM 3 o GraspGen.
2. `run_02_perception.log` e `run_02/`: esecuzione nuova di planner, capture e SAM 3
   mentre terminava il download del modello visivo. Piano da Ollama Qwen 2.5 3B,
   `surgical scissors`, `tray_2` → `tray_1`; SAM 3 confidenza 0.9429, 1.261 pixel.
   La catena è stata fermata esplicitamente con `--stop-after segment`.
   Tempo complessivo registrato: 14.5 s; piano 7.457 s e SAM 3 6.95 s.
3. Il download di `qwen3.5:4b` è terminato alle 18:28:59; il servizio dichiara
   capacità `vision`, 4.2B parametri, quantizzazione Q4_K_M, dimensione
   3.324.173.934 byte e digest
   `d8b0f5e9760cd1682034f292d7ef72ec46f432149be0df7574bf2d6e92e38c04`.
   Questi dati, insieme al digest di Qwen 2.5, sono in `ollama_models.json`.
4. `run_03.log` e `run_03/`: nuova esecuzione completa, partita alle 18:29 circa,
   senza riutilizzare le inferenze di `run_02` o le prove storiche. Entrambi i
   voti visivi hanno accettato la segmentazione. Il fit ha corretto il **40%**
   delle etichette, ottenendo quattro fette handle, tre grasp e tre blade.
   L'intervallo finale è **[0.43, 0.67]**: **215 pixel / 215 punti 3D**, pari al
   17.05% della maschera iniziale. I due voti hanno entrambi dichiarato confidenza
   high, ma le loro etichette differiscono: la correzione geometrica è effettiva,
   non un accordo perfetto dei modelli. Tempo refine: **126.67 s**.
5. Il primo avvio della simulazione nella stessa run si è fermato prima del
   movimento: `Cloud proxy must be a non-degenerate closed convex hull`.
   L'involucro prodotto dal percorso standard di Trimesh era aperto. La sola
   normalizzazione, provata in un primo tentativo di ripresa, non ha risolto il
   problema per questi esatti punti dopo la trasformazione nella cella.
   La correzione finale usa direttamente la triangolazione SciPy e conserva i
   vertici metrici. Le dimensioni sono circa **11.53 × 29.61 × 2.25 mm**, il
   volume circa **4.14e-7 m³**, con **42 facce** e mesh chiusa. Il controllo è in
   `hull_check.json`. Non sono stati allentati i limiti di collisione o aggiunti
   volumi alla nuvola.
6. Gli errori originali sono conservati in `run_03/diagnostics/` e
   `run_03/diagnostics/resume_unit_scale_failure/`; i log della ripresa sono
   `run_03_resume.log` e `run_03_resume_02.log`. La seconda ripresa usa
   `--from-stage simulate`: piano, maschere, nuvola e primo batch GraspGen della
   stessa run restano gli input effettivi. Il comando completo e quello di
   ripresa sono salvati come array JSON nei file `run_03_command.json` e
   `run_03_resume_command.json`.

7. La ripresa finale ha completato il deposito nel **primo batch**, mantenendo i
   200 candidati generati alle 18:31. Lo stadio simulate è terminato alle 18:35:24
   e lo stadio video alle 18:35:38. Le pause fra questi orari includono la diagnosi
   e le correzioni del problema di mesh, non soltanto tempi di inferenza.

## Esito misurato della run finale

| Misura | Risultato registrato |
|---|---|
| SAM 3 | confidence 0.9429; 1.261 pixel nella maschera selezionata |
| Refine visivo | Qwen 3.5 4B; due voti; 215 pixel; intervallo [0.43, 0.67] |
| Nuvola inviata al backend | 215 punti metrici; hash verificato dal report GraspGen |
| Proposte GraspGen conservate | 200 |
| Scarti prima della scelta | 55: 54 per geometria bilaterale/chiusura e uno durante il trasferimento |
| Proposta scelta | **56ª per punteggio**, `server_index=55`, score originale **0.7055125832557678** |
| Proposte successive | 144 non verificate; mostrate con questo stato nel video |
| Correzione geometrica della proposta | parametro verticale 40 mm; spostamento lungo asse di chiusura −11.6429 mm |
| Apertura di chiusura stimata | 17.2949 mm |
| Nuova valutazione GraspGen della posa corretta | Nessuna: `model_rescored=false` |
| Tempo di pianificazione registrato | 3.124 s |
| Tempo simulato del movimento | 44.5875 s |
| Esito esecuzione | `COMPLETED`; controlli runtime e collisioni campionate passati |
| Deposito | proxy dentro il vassoio di destinazione, tre contatti, fermo |
| Posizione finale del proxy nel world simulato | [0.6108959691, 0.4161891295, 0.0919806816] m |
| Filmato PyBullet sorgente | 465 frame, 10 FPS, 46.5 s inclusa stabilizzazione finale |
| Video completo | H.264, 1280×720, 10 FPS, 2.228 frame, **222.8 s** |

Il parametro verticale e quello laterale del raffinamento non sono le componenti
XYZ della stessa traslazione: il secondo è espresso lungo l'asse inclinato della
pinza. La traslazione complessiva nel riferimento base, riportata dal codice, è
[-0.0097171640, 0.0062281373, 0.0384688085] m. Il video mostra proposta originale e
posa corretta separatamente.

I tempi dei singoli stadi sono: planner 7.940 s, capture 0.068 s, SAM 3 6.129 s,
refine 126.675 s, deproject 0.018 s, GraspGen 1.396 s, simulazione/registrazione
44.668 s, montaggio video 13.702 s. Non costituiscono una misura del tempo totale
di preparazione: download, avvio servizi e diagnosi sono descritti nel registro.

Nel file `graspgen_sim_motion_validation.json`, `data.status` conserva il valore
`PLANNED_NOT_EXECUTED` del momento di pianificazione: il codice esistente non lo
aggiorna dopo il moto riuscito. L'esito dell'esecuzione è verificato invece in
`clip_simulation_result.json`: `trajectory_executed=true`, `status=COMPLETED`,
`motion.tool_settled_on_destination=true`, con gli errori misurati per ogni fase.
Non si usa il solo stato di pianificazione per dichiarare il deposito riuscito.

## File da aprire

Tutti i collegamenti seguenti si riferiscono ai nuovi artefatti di questa sessione.

| Artefatto | Collegamento |
|---|---|
| Video completo: prompt, segmentazione, refine, tutti i candidati, robot | [real_pipeline_evidence.mp4](../data/outputs/real_refine_e2e_20261130/run_03/real_pipeline_evidence.mp4) |
| Solo movimento PyBullet | [clip_simulation.mp4](../data/outputs/real_refine_e2e_20261130/run_03/simulation/clip_simulation.mp4) |
| Capitoli, timeline di tutti i candidati e hash dei sorgenti video | [real_pipeline_evidence.json](../data/outputs/real_refine_e2e_20261130/run_03/real_pipeline_evidence.json) |
| Risultato del movimento e deposito | [clip_simulation_result.json](../data/outputs/real_refine_e2e_20261130/run_03/simulation/clip_simulation_result.json) |
| Scarti, selezione e controlli di pianificazione | [graspgen_sim_motion_validation.json](../data/outputs/real_refine_e2e_20261130/run_03/simulation/graspgen_sim_motion_validation.json) |
| Traiettorie articolari verificate | [graspgen_sim_joint_path.npz](../data/outputs/real_refine_e2e_20261130/run_03/simulation/graspgen_sim_joint_path.npz) |
| Trasformazioni e ipotesi della scena | [clip_simulation_manifest.json](../data/outputs/real_refine_e2e_20261130/run_03/simulation/clip_simulation_manifest.json) |
| Richiesta effettiva al planner | [plan_prompt.json](../data/outputs/real_refine_e2e_20261130/run_03/plan_prompt.json) |
| Risposta integrale del planner | [plan_responses.json](../data/outputs/real_refine_e2e_20261130/run_03/plan_responses.json) |
| Richieste refine, con immagini e schema | [voto 1](../data/outputs/real_refine_e2e_20261130/run_03/real_refine_prompt_01.json), [voto 2](../data/outputs/real_refine_e2e_20261130/run_03/real_refine_prompt_02.json) |
| Risultato refine, etichette originali e fit | [real_refinement.json](../data/outputs/real_refine_e2e_20261130/run_03/real_refinement.json) |
| Maschera SAM 3 e zona finale | [SAM 3](../data/outputs/real_refine_e2e_20261130/run_03/real_segmentation_overlay.png), [refine](../data/outputs/real_refine_e2e_20261130/run_03/real_refined_overlay.png) |
| Tutte le pose originali GraspGen | [grasp_graspgen.json](../data/outputs/real_refine_e2e_20261130/run_03/grasp_graspgen.json) |
| Versioni runtime, GPU e immagine Docker | [environment.json](../data/outputs/real_refine_e2e_20261130/environment.json) |
| Modelli Ollama, capacità e digest | [ollama_models.json](../data/outputs/real_refine_e2e_20261130/ollama_models.json) |
| Verifiche indipendenti dell'output finale | [verification.json](../data/outputs/real_refine_e2e_20261130/verification.json) |
| Diff dei file modificati e dei nuovi sorgenti/documenti | [source_changes.patch](../data/outputs/real_refine_e2e_20261130/source_changes.patch) |

Nel video completo, il capitolo SAM 3/refine inizia a **00:23**, i candidati a
**02:00**, il movimento robot a **02:49.3**. I cartelli dei prompt possono essere
messi in pausa; il JSON contiene il testo completo e i payload originali.

## Verifica finale

Il controllo finale ha verificato gli stati COMPLETED di tutti gli otto report,
il backend LLM effettivo, SAM 3 e GraspGen effettivi, entrambi i payload visivi,
le immagini e gli hash dei prompt, la provenienza maschera/cattura, l'hash della
nuvola, l'applicazione della stessa trasformazione a tutti i 200 candidati e ai
punti, la corrispondenza esatta dei 200 verdetti e dei punteggi nel video e gli
hash di ogni sorgente del manifest. Ha controllato anche numero e velocità dei
frame e decodificato integralmente l'MP4 senza errori. Sono stati ispezionati
visivamente prompt, candidato scelto, correzione geometrica e scene del moto.

L'ultima suite è passata: **88 test in 10.329 s**, risultato `OK` in
`tests_after_hull.log`. Include i contratti della pipeline real, il refine,
l'adattatore clip, il profilo robot, la gestione degli stadi, il sistema e le
nuove evidenze. I messaggi di errore/annullamento prodotti dai test negativi sono
attesi; l'esito della suite è il riepilogo unittest. I test dedicati alle evidenze
usano fixture sintetiche separate dai risultati reali di `run_03`.

## Limiti della simulazione presenti nella repo

La nuvola deriva dalla sola zona mantenuta dal refine. L'adattatore crea un
involucro convesso di quei punti: riempie concavità e zone non osservate e, con il
refine attivo, rappresenta un **proxy della zona di presa**, non l'intero
strumento. Il video non deve essere interpretato come una ricostruzione CAD
fedele di forbici o pinze.

La trasformazione camera/piano della clip è nominale e l'oggetto viene collocato
sul vassoio della cella simulata. La stessa trasformazione viene applicata a
nuvola e pose GraspGen. La scala di profondità non è verificata e la distorsione
non viene corretta. Sono modellati gli ostacoli della cella configurata, non tutti
gli oggetti visibili nella registrazione.

Il controllo verifica geometria di chiusura, IK, limiti articolari e collisioni
campionate della traiettoria nella scena modellata. La pinza viene azionata
cinematicamente e il trasporto usa un vincolo fisso ideale. Attrito, forza e
stabilità fisica della presa non sono validati. `hardware_motion_allowed` e
`physical_grasp_validated` restano falsi.
