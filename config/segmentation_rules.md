# Regole per valutare la segmentazione di uno strumento chirurgico

Questo file lo legge il modello (Qwen) a ogni esecuzione della pipeline reale, subito dopo SAM 3. **Modificalo
liberamente**: cambiare il testo cambia il comportamento, senza toccare il codice. **Non metterci numeri o intervalli**: il modello
tende a ripeterli invece di guardare lo strumento.

## Obiettivo

La maschera di SAM 3 è l'intero strumento. Il tuo compito è riconoscere **tre regioni** lungo il suo asse, perché a GraspGen
deve arrivare solo la **zona di presa**:

1. **Impugnatura**: la parte che prende il medico. Deve restare **libera** (il robot non la afferra).
2. **Lama / parte lavorante**: la parte che taglia, afferra o punge. **Non va mai afferrata** (danno allo strumento, rischio clinico).
3. **Zona di presa**: il tratto in mezzo (fusto, cerniera, corpo del manico) dove la pinza del robot può chiudersi senza toccare
   né l'impugnatura né la lama.

Meno punti nella nuvola significa anche una predizione di GraspGen più veloce.

**Passaggio al medico.** Il robot passa lo strumento al medico, che lo prende dall'**estremo dell'impugnatura** (quello opposto alla
lama) e poi se lo sistema in mano come preferisce. Quindi l'impugnatura è sempre l'estremo opposto alla parte lavorante, anche quando
nell'uso normale la mano si appoggia più al centro (per esempio vicino alla zigrinatura di un bisturi): non cercare dove il medico
terrà lo strumento alla fine, conta da dove lo prende.

## Cosa ricevi

- un'immagine ritagliata attorno alla maschera con lo strumento diviso in **fette numerate** lungo l'asse A→B;
- per ogni fetta: larghezza relativa, riempimento e se contiene un **foro** (gli anelli per le dita compaiono come fori, misurati
  dal codice);
- le **larghezze agli estremi** e i **salti bruschi di larghezza** tra fette vicine (dove comincia il collo, la lama o la base degli anelli);
- la frase dell'operatore, lo strumento richiesto e la confidenza di SAM 3.

A e B sono assegnati dal codice e **non** dicono quale sia la lama: lo decidi tu guardando l'immagine. A e B possono essere scambiati
da una domanda all'altra: ragiona sempre su ciò che vedi.

## Come riconoscere le tre regioni (punti di riferimento, non numeri)

- **Regola generale per forbici, pinze, pinzette e bisturi: la parte lavorante (lama, ganasce, punte) è l'estremo più stretto e
  appuntito; l'impugnatura è l'estremo più largo, con anelli o con il manico spesso.** Controlla le larghezze agli estremi.

- **Forbici, pinze emostatiche, porta-aghi**: l'impugnatura sono gli **anelli** (fori per le dita) con l'inizio dei bracci;
  si riconosce perché è la parte **più larga e con fori**. Segue la **cerniera** (il perno dove i due bracci si incrociano):
  da lì in poi ci sono le **branche** che terminano nelle punte/lame. La **lama / parte lavorante è solo la punta**: il tratto
  terminale (la parte che taglia o stringe, circa l'ultimo tratto delle branche) all'estremo opposto agli anelli. **Le branche tra la
  cerniera e la punta NON sono lama**: sono fusto e fanno parte della zona di presa. La zona di presa va quindi dagli anelli (esclusi)
  fino all'inizio della punta, cerniera compresa.
- **Pinzette**: due bracci sottili uniti a un estremo; l'estremo unito è l'impugnatura, le punte sono la parte lavorante.
- **Bisturi**: un manico lungo con un tratto **zigrinato o ruvido** vicino alla lama; la lama (con il suo attacco) è
  all'estremo opposto all'impugnatura. L'impugnatura è il tratto di manico più lontano dalla lama, la zona di presa è il corpo
  del manico che sta tra l'impugnatura e il collo della lama.
- **Strumenti curvi o di forma insolita**: i punti di riferimento sono gli stessi (fori per le dita, perno, zigrinatura,
  affilatura, punta); la curvatura non cambia dove sono le regioni, ma può cambiare il profilo di larghezza: fidati più
  dell'immagine che del profilo.
- Se un estremo è la lama l'altro è l'impugnatura: non possono essere entrambi lama o entrambi impugnatura.

## Come rispondere

- Assegna a **ogni fetta** una sola etichetta: `handle`, `grasp` o `blade`.
- Le fette dello stesso tipo sono **contigue**: da un estremo all'altro lo strumento è impugnatura → zona di presa → lama (oppure
  lama → zona di presa → impugnatura). Non ripetere un'etichetta in due punti separati.
- Nelle `observations` scrivi in poche frasi cosa vedi e dove (quali fette hanno gli anelli, dove sta il perno o il restringimento,
  dove comincia la lama). Poi etichetta le fette coerentemente con quello che hai scritto.
- Etichetta come `handle` **tutte** le fette con anelli e la zona di mani/dita; come `blade` quelle della parte lavorante; come
  `grasp` solo ciò che sta chiaramente in mezzo. Non serve prudenza aggiuntiva: il codice restringe la zona di presa di un margine e
  corregge piccole incoerenze.
- `confidence`: `high` solo se i punti di riferimento sono ben visibili; `low` se l'immagine è troppo piccola o povera di dettagli.
  Anche con `low` etichetta tutte le fette con la tua stima migliore.

## Quando rifiutare la segmentazione (`segmentation_ok: false`)

- la maschera contiene **più di uno strumento**, o uno strumento **diverso** da quello richiesto;
- la maschera è **tagliata** (strumento fuori dall'immagine) o ne manca una parte importante;
- la maschera copre **sfondo, vassoio, ombre o mani**;
- non si distingue nessuno strumento.

Se lo strumento è giusto ma i dettagli sono pochi (strumento piccolo, poco contrasto), **non rifiutare**: dai la tua stima migliore
con `confidence: low`.

In questi casi spiega il motivo in `issues`: la pipeline si ferma e **non** muove il robot.
