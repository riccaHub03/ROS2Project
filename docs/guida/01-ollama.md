# 1. Ollama (Qwen): il piano e la revisione della maschera

[← indice](README.md) · [2. Camera →](02-camera-realsense.md)

## A cosa serve

Qwen, servito da Ollama, entra in **due stadi** della pipeline:

| Stadio | Cosa chiede a Qwen | Uscita |
|---|---|---|
| `plan` | trasformare la frase dell'operatore in *strumento*, *vassoio di partenza*, *vassoio di arrivo* | `plan.json` |
| `refine` | guardare la maschera di SAM 3 divisa in 10 fette ed etichettare ogni fetta come impugnatura / presa / lama | `real_refinement.json` + overlay |

Il nome dello strumento scelto da `plan` è anche il **prompt di testo di SAM 3** ([3. SAM 3](03-sam3.md)).

## Dove gira e come si collega

| Cosa | Valore |
|---|---|
| Protocollo | HTTP + JSON, porta **11434** |
| Piano | API compatibile OpenAI: `POST /v1/chat/completions` |
| Revisione | API nativa: `POST /api/chat` con `format` = **schema JSON** (la risposta è sempre ben formata), `think`, immagine in base64 |
| Controlli | `GET /api/tags` (elenco dei modelli installati) |

Due installazioni possibili:

- **PC del laboratorio:** Ollama "del progetto", in `.local/ollama/` (binario e modelli dentro la cartella del progetto, niente
  installazione di sistema). Si avvia in un terminale dedicato con `bash scripts/run_ollama.sh` e risponde su `127.0.0.1:11434`.
- **Portatile Windows + WSL:** Ollama per Windows. Dal container lo si raggiunge all'IP dell'host Windows visto dalla WSL
  (`172.19.128.1` su questo PC; si legge con `ip route | grep default` nella WSL). Ollama per Windows ascolta solo su
  `127.0.0.1` finché non si imposta la variabile di Windows `OLLAMA_HOST=0.0.0.0`.

**Come la pipeline trova Ollama**, in ordine: `--ollama-url` → variabile `OLLAMA_HOST` → `localhost` → `127.0.0.1` →
`172.19.128.1`. Il primo che risponde vince.

## File e varianti

| File | Dove si lancia | Funzione | Varianti e opzioni (predefinito) |
|---|---|---|---|
| `scripts/run_ollama.sh` | host del PC del laboratorio, terminale dedicato da lasciare aperto | avvia l'Ollama del progetto su `127.0.0.1:11434` | nessuna opzione; le scelte sono nelle variabili (vedi sotto) |
| `run_pipeline_real.py` | container | tutta la pipeline | `--llm-model M` modello per piano **e** revisione · `--refine-model M` modello diverso solo per la revisione · `--require-llm` niente ripiego se Qwen non risponde · `--llm-timeout S` attesa del piano (**12 s**) · `--ollama-url URL` · `--expected-keyword K` rifiuta un piano con un altro strumento · `--no-refine` salta la revisione · `--refine-votes 1\|2` (**2**) · `--refine-no-image` · `--refine-thinking` · `--refine-timeout S` (**180 s**) · `--refine-rules FILE` |
| `pipeline/plan.py` | container: `python3 -m pipeline.plan` | solo lo stadio `plan` | `--instruction "…"` · `--model M` (**`qwen2.5:3b`**, vedi avvertenza) · `--tool NOME` forza lo strumento · `--offline` parser a parole chiave, senza Qwen · `--ollama-url` |
| `pipeline/real/refine.py` | container: `python3 -m pipeline.real.refine` | solo lo stadio `refine` | `--llm-model` (**`qwen3.5:9b`**) · `--votes` · `--no-image` · `--thinking` · `--timeout` · `--max-blade` (**0,30**) · `--max-handle` (**0,40**) · `--margin` (**0,03**) · `--no-shape-hints` · `--rules` |
| `config/segmentation_rules.md` | — | regole in italiano che Qwen legge per etichettare le fette | si modifica a mano; il file e il suo hash finiscono nel report |
| `scripts/check_services.sh` | container | controlla Ollama raggiungibile e **modello installato** | `--llm-model M` (**`qwen3.5:9b`**): passare lo stesso modello della pipeline |

### Comandi tipici

```bash
bash scripts/run_ollama.sh                                     # PC del laboratorio, terminale dedicato
bash scripts/check_services.sh --llm-model qwen3.5:4b          # nel container
python3 run_pipeline_real.py ... --llm-model qwen3.5:4b --require-llm --llm-timeout 90           # stesso modello per tutto
python3 run_pipeline_real.py ... --llm-model qwen3.5:4b --refine-model qwen3.5:9b --require-llm  # piano veloce, revisione accurata
```

## Parametri scelti e perché

| Parametro | Valore | Perché |
|---|---|---|
| Modello | `qwen3.5:4b` o `qwen3.5:9b` | modelli locali (niente dati in rete) che stanno nella RAM accanto a SAM 3. Misure sulla clip di laboratorio: il **9B** impiega circa 80 s per strumento con 2 domande e ha etichettato bene pinze, forbici e bisturi; il **4B** circa 25 s a domanda, ma sul bisturi ha messo la lama all'estremo sbagliato in una delle due risposte. Per le prove veloci 4B, per la revisione quando conta 9B (`--refine-model`) |
| `--require-llm` | sempre in laboratorio | senza, se Ollama non risponde il piano ripiega **in silenzio** su un parser a parole chiave: la prova sembra riuscita ma Qwen non è stato usato |
| `--llm-timeout` | **90** in laboratorio (predefinito 12) | il primo caricamento di un modello "freddo" richiede 15–60 s; con 12 s il piano scade alla prima chiamata |
| `--refine-votes` | 2 | la domanda si ripete con l'asse invertito e i voti si sommano fetta per fetta: corregge le etichette sbagliate isolate |
| Risposta | schema JSON | un modello da 4–9B sbaglia i numeri e il formato; con lo schema la risposta è sempre valida e il codice cerca la suddivisione coerente più vicina ([docs/segmentation-llm.md](../segmentation-llm.md)) |
| `OLLAMA_KEEP_ALIVE=0` | in `run_ollama.sh` | Qwen libera la RAM subito dopo la risposta, prima che SAM 3 carichi i suoi pesi sulla CPU |
| `OLLAMA_MAX_LOADED_MODELS=1`, `OLLAMA_NUM_PARALLEL=1` | in `run_ollama.sh` | un solo modello e una sola richiesta alla volta: memoria prevedibile |
| `CUDA_VISIBLE_DEVICES=-1` | in `run_ollama.sh` | Ollama sulla CPU: la GPU resta a SAM 3 e GraspGen |
| `OLLAMA_HOST=127.0.0.1:11434` | in `run_ollama.sh` | il servizio non è esposto sulla rete del laboratorio |

> **Avvertenza sui modelli predefiniti.** Se non si passa `--llm-model`, il piano usa `qwen2.5:3b`, la revisione `qwen3.5:9b` e
> `check_services.sh` controlla `qwen3.5:9b`: tre modelli diversi, e il primo di solito non è installato. **Passare sempre
> `--llm-model`, con lo stesso valore, a controlli e pipeline.**

## Verifica

```bash
curl -s http://127.0.0.1:11434/api/tags          # Ollama risponde? quali modelli ha?
ollama list                                       # stessi modelli, dal terminale dove gira Ollama
ollama pull qwen3.5:4b                            # se il modello manca
bash scripts/check_services.sh --llm-model qwen3.5:4b
```

## Problemi visti e rimedi

| Sintomo | Causa | Rimedio |
|---|---|---|
| `Ollama: nessun server risponde` | servizio spento, oppure URL sbagliato dal container | avviare `run_ollama.sh` (o Ollama per Windows con `OLLAMA_HOST=0.0.0.0`); `--ollama-url http://<host>:11434/v1/chat/completions` |
| `modello assente` | modello non scaricato in *quell'* Ollama (quello del progetto e quello di Windows hanno modelli separati) | `ollama pull <modello>` nell'Ollama che si usa |
| il piano scade al primo tentativo | modello freddo, `--llm-timeout` 12 s | `--llm-timeout 90` |
| la revisione risponde HTTP 400 | la build di Ollama o il modello non accetta immagini | `--refine-no-image` |
| piano "riuscito" ma con lo strumento sbagliato | ripiego sul parser senza `--require-llm` | `--require-llm`, e `--expected-keyword` nelle prove ripetute |
| memoria esaurita quando parte SAM 3 | Qwen ancora caricato | usare `run_ollama.sh` (keep-alive 0) o, con Ollama per Windows, `OLLAMA_KEEP_ALIVE=0` |

## Stato

Piano e revisione provati con Qwen 3.5 4B e 9B sulla registrazione della RealSense del laboratorio (pinze, forbici, bisturi).
Controllare sempre `real_refined_overlay.png`: la "confidenza" dichiarata dal modello non è un indicatore affidabile.
