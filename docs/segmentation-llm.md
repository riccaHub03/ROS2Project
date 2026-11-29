# Revisione della segmentazione con Qwen (stadio `refine`)

Dopo SAM 3 e prima della nuvola di punti, la pipeline reale chiede a Qwen (Ollama) di **valutare la maschera** e di
sceglierne la **zona centrale**. A GraspGen arriva solo quella: la lama/punta non viene afferrata, l'impugnatura resta libera
per il medico e la nuvola ha meno punti (predizione più veloce).

```
plan (Qwen) → capture → segment (SAM 3) → refine (Qwen + regole .md) → deproject → grasp (GraspGen)
```

## Come funziona (pensato per un modello locale piccolo)

Un modello da 4–9B riconosce bene *cose* (anelli, perno, lama) ma sbaglia i *numeri* e le etichette A/B. Quindi non gli si chiede
nessun numero:

1. **Il codice** divide lo strumento lungo il suo asse in 10 fette uguali e misura per ognuna larghezza, riempimento e se contiene un
   **foro** (gli anelli per le dita).
2. **Qwen** vede l'immagine con le fette numerate e le regole (`config/segmentation_rules.md`) e assegna a **ogni fetta** una di tre
   etichette: `handle` (impugnatura), `grasp` (zona di presa), `blade` (lama / parte lavorante). La risposta è vincolata da uno
   **schema JSON** (Ollama `format`): è sempre ben formata e le etichette sono sempre del set chiuso. Non può più "sbagliare il formato".
3. **Il codice cerca la suddivisione coerente più vicina**: impugnatura | presa | lama (o il contrario), ognuna un tratto continuo
   attaccato a un estremo. Un'etichetta sbagliata qua e là viene **corretta**, non rifiutata. I fori misurati contano più dei voti:
   gli anelli sono sempre impugnatura.
4. **Quale estremo è l'impugnatura lo decide anche la forma misurata**: gli anelli (fori) o, in mancanza, l'estremo più largo
   (la parte lavorante di bisturi, forbici, pinze e pinzette è la più stretta). Se il modello mette l'impugnatura dall'altra parte, la
   forma vince e lo dice in una warning ("using the measured orientation"). Per strumenti con la parte lavorante larga (spatole,
   divaricatori) c'è `--no-shape-hints`. Il modello riceve anche le larghezze agli estremi e i salti bruschi di larghezza
   (dove comincia il collo o la lama), e vede lo strumento **senza tinta** (solo il contorno), perché una lama sottile o la
   zigrinatura non devono essere coperte.
5. Con `--votes 2` (default) la domanda si ripete con l'asse invertito e le etichette si sommano fetta per fetta. Se le due risposte
   si contraddicono troppo, si usa quella **più coerente con se stessa** invece di rifiutare.
6. **Lunghezza massima delle regioni agli estremi:** la lama è solo la punta (`--max-blade`, default 0,30 della lunghezza) e
   l'impugnatura solo l'estremo da cui si prende (`--max-handle`, default 0,40). Se il modello etichetta di più, le fette in
   eccesso diventano zona di presa. Sono la traduzione in codice della scelta "per forbici e pinze la lama è solo la punta".
7. La **zona di presa** è il tratto in mezzo, ristretto di un margine (`--margin`, 0.03) e limitato: dentro `[0.15, 0.85]`, larghezza
   massima 0.60, minima 0.10.

## Quando lo stadio fallisce (e solo allora)

- tutte le risposte dicono `segmentation_ok: false` (strumento sbagliato, più strumenti, maschera tagliata, sfondo): con il motivo;
- nessuna suddivisione spiega le etichette (oltre il 40% incoerente anche per la risposta migliore);
- la zona risulta più corta di 0.10 della lunghezza;
- Ollama non risponde / il modello non esiste: nessun ripiego sulla maschera intera (conterrebbe lama e impugnatura).
  Per saltare la revisione serve `--no-refine`, esplicito.

## Uso

```bash
python3 run_pipeline_real.py --source ros2 ... --llm-model qwen3.5:9b          # stessa LLM per piano e revisione
python3 run_pipeline_real.py ... --llm-model qwen3.5:4b --refine-model qwen3.5:9b   # modelli diversi
python3 -m pipeline.real.refine --llm-model qwen3.5:9b --rules config/segmentation_rules.md   # stadio da solo
python3 -m pipeline.real.deproject --refinement data/outputs/real_refinement.json
```

| Opzione | Significato |
|---|---|
| `--llm-model`, `--refine-model` | modello Ollama (default della revisione: `qwen3.5:9b`; i tag esatti sono quelli di `ollama list`) |
| `--refine-rules FILE` | file Markdown delle regole |
| `--refine-votes 1\|2` | 2 (default): anche con A/B scambiati, etichette sommate per fetta; 1: una domanda (più veloce) |
| `--max-blade F`, `--max-handle F` | (stadio `refine`) lunghezza massima di lama e impugnatura, in frazione della lunghezza (0,30 / 0,40) |
| `--no-shape-hints` | (solo stadio `refine`) la forma misurata non decide l'estremo dell'impugnatura |
| `--refine-no-image` | manda solo il profilo numerico (se il modello non accetta immagini) |
| `--refine-timeout S` | secondi per risposta (default 180, serve per i modelli su CPU) |
| `--no-refine` | salta la revisione: GraspGen riceve l'intera maschera |

Output: `real_refinement.json` (modello, regole e prompt con SHA-256, risposta grezza, intervallo applicato, pixel prima/dopo),
`real_refined_mask.png`, `real_refined_overlay.png` (verde = zona tenuta, arancio = parte esclusa, asse A→B con le tacche).

## Perché non si usa più un intervallo

Con un intervallo d'esempio nelle regole Qwen lo ripeteva ([0.35, 0.65] sia sulle pinze sia sul bisturi) e lo seguiva anche
quando lo cambiavo: non guardava lo strumento. Poi, chiedendogli i confini come numeri liberi, il 9B sbagliava spesso il formato
(regioni che non toccano un estremo, sovrapposte) e lo stadio rifiutava anche le pinze. Con le etichette per fetta + suddivisione
coerente non rifiuta più.

## Cosa ho misurato (clip, frame 300, Qwen 3.5 9B, 2 domande, ~80 s per strumento)

| Strumento | Regioni (A→B) | Zona di presa (t) | Pixel tenuti |
|---|---|---|---|
| pinze | impugnatura 3 fette · presa 5 · lama 2 | [0,33 · 0,77] | 29% |
| forbici | impugnatura 2 · presa 7 · lama 1 | [0,24 · 0,84] | 41% |
| bisturi | impugnatura 3 · presa 4 · lama 3 | [0,33 · 0,67] | 39% |

Il 4B (≈25 s a domanda) funziona anch'esso su tutti e tre, ma sul bisturi ha messo la lama all'estremo sbagliato in una delle due
risposte e ha detto `high`: la confidenza del modello non è un indicatore affidabile. Controlla sempre `real_refined_overlay.png`
(blu = impugnatura, verde = presa, rosso = lama).

## Da controllare con il modello vero

- Se Qwen 3.5 nella tua build di Ollama **accetta immagini**: se risponde con errore HTTP 400 usa `--refine-no-image`.
- I modelli "thinking" possono impiegare molto: i blocchi `<think>` vengono rimossi, il timeout è regolabile.
- Il valore dei limiti (0.15/0.60) è prudente ma arbitrario: confronta `real_refined_overlay.png` su qualche strumento vero.
