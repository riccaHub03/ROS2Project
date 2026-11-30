"""Stage ``real_refinement``: Qwen (LLM) valuta la maschera di SAM 3 con le regole di un file Markdown e la restringe alla zona di presa.

Perche': a GraspGen deve arrivare solo la zona di presa. La lama/punta non va afferrata e l'impugnatura deve restare libera
per il medico; meno punti nella nuvola significa anche una predizione piu' veloce.

Come (pensato per un LLM locale piccolo, che sbaglia i numeri ma riconosce bene le cose):
  1. il codice divide lo strumento lungo il suo asse in ``SLICES`` fette uguali e misura per ognuna larghezza, riempimento e se
     contiene un foro (gli anelli per le dita);
  2. Qwen vede l'immagine con le fette numerate e le regole del file MD e assegna a OGNI fetta un'etichetta chiusa:
     ``handle`` (impugnatura), ``grasp`` (zona di presa) o ``blade`` (lama / parte lavorante). La risposta e' vincolata da uno schema
     JSON (Ollama ``format``): sempre valida, niente numeri liberi da inventare;
  3. il codice cerca la suddivisione COERENTE piu' vicina alle etichette: impugnatura | presa | lama (o il contrario), ognuna un tratto
     continuo attaccato a un estremo. Un'etichetta sbagliata qua e la' non provoca un rifiuto: viene "corretta" dalla suddivisione.
     Con ``--votes 2`` la domanda si ripete con l'asse invertito e i voti si sommano fetta per fetta;
  4. la zona di presa e' il tratto in mezzo, ristretto di un margine e limitato (mai vicino agli estremi, ne' troppo stretta ne'
     troppo larga).

Lo stadio FALLISCE solo se: il modello dice che la maschera non e' valida (strumento sbagliato, piu' strumenti, tagliata, sfondo) in
tutte le risposte; le etichette sono cosi' incoerenti che nessuna suddivisione le spiega (> ``MAX_MISMATCH``); Ollama non risponde;
la zona risulta troppo corta. Non c'e' ripiego sulla maschera intera (conterrebbe lama e impugnatura): ``--no-refine`` e' l'unico modo
per saltare lo stadio e va chiesto.

Input : ``real_segmentation.json`` + ``real_capture.json`` + ``plan.json`` + file di regole ``.md``
Output: ``real_refinement.json`` -> data: votes (etichette per fetta), fit (ordine, fette per regione, incoerenza), regions,
        applied_keep_from/to, model, rules_sha256, pixels_before/after, source_mask_sha256 · artifacts: mask_png, overlay_png

Run alone:  python -m pipeline.real.refine --llm-model qwen3.5:9b --rules config/segmentation_rules.md
"""

from __future__ import annotations

import base64
import hashlib
import io
import json
import logging
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
from PIL import Image, ImageDraw

from pipeline import plan as plan_stage
from pipeline.common import paths
from pipeline.common.cli import run_cli, stage_parser
from pipeline.common.report import StageError, StageReport, file_sha256, stage_run, write_json
from pipeline.common.vision import TARGET_COLOR, blend

STAGE = "real_refinement"
log = logging.getLogger(STAGE)
REAL_REFINEMENT = "real_refinement.json"
DEFAULT_RULES = Path(__file__).resolve().parents[2] / "config" / "segmentation_rules.md"
DEFAULT_MODEL = "qwen3.5:9b"
DEFAULT_TIMEOUT_S = 180.0
SLICES = 10                    # equal slices of the instrument length that the model labels
CROP_MARGIN = 0.25
CROP_SIDE_PX = 640
MIN_MASK_PIXELS = 50
# Hard limits on the final zone (fractions of the instrument length): never within EDGE of an end, never narrower than MIN_KEEP
# (too few points for GraspGen), never wider than MAX_KEEP (it would include blade/handle).
EDGE, MIN_KEEP, MAX_KEEP = 0.15, 0.10, 0.60
MAX_BLADE, MAX_HANDLE = 0.30, 0.40    # longest blade / handle region (fraction of the length): the blade is only the tip, the handle only the grip end
MARGIN = 0.03                  # safety gap kept between the grasp zone and the handle / blade regions
VOTES = 2                      # questions asked: 1 = once; 2 = also with A<->B flipped (votes are summed per slice)
MAX_MISMATCH = 0.40            # share of slices whose labels no consistent handle|grasp|blade split can explain
HOLE_PRIOR = 3.0               # weight of "a slice with a finger ring is handle": measured, so it outweighs the model answers
HINT_PRIOR = 20.0              # weight of the measured orientation hint (wider end = handle): decisive, but reported when it overrules
TAPER_RATIO = 0.80             # the narrower end must be at most this fraction of the wider one for the taper to count
LABELS = ("handle", "grasp", "blade")
CONFIDENCES = ("high", "medium", "low")

RESPONSE_SCHEMA = {
    "type": "object",
    "properties": {
        "segmentation_ok": {"type": "boolean"},
        "issues": {"type": "string"},
        "observations": {"type": "string"},
        "labels": {"type": "array", "items": {"type": "string", "enum": list(LABELS)}, "minItems": SLICES, "maxItems": SLICES},
        "confidence": {"type": "string", "enum": list(CONFIDENCES)},
    },
    "required": ["segmentation_ok", "issues", "observations", "labels", "confidence"],
}

OUTPUT_CONTRACT = f"""\

## Formato della risposta (obbligatorio)

L'immagine mostra lo strumento diviso in {SLICES} fette numerate da 0 a {SLICES - 1} lungo l'asse A->B. Assegna a OGNI fetta una sola
etichetta: `handle` (impugnatura), `grasp` (zona di presa) o `blade` (lama / parte lavorante). Le fette di un tipo sono contigue: da
un estremo all'altro lo strumento e' impugnatura, poi zona di presa, poi lama (oppure lama, zona di presa, impugnatura): decidi tu in
quale verso, guardando l'immagine. Un estremo e' l'impugnatura e l'altro la lama.

Rispondi SOLO con un oggetto JSON, senza testo prima o dopo, con questi campi in quest'ordine:
{{"segmentation_ok": true|false, "issues": "<problemi della maschera o stringa vuota>",
 "observations": "<per ogni gruppo di fette cosa vedi: anelli, perno, restringimento, zigrinatura, lama; al massimo tre frasi>",
 "labels": [{SLICES} etichette, una per fetta, nell'ordine delle fette 0..{SLICES - 1}],
 "confidence": "high"|"medium"|"low"}}"""


# ------------------------------------------------------------------------------------------------ geometry (pure)
def mask_axis(mask: np.ndarray) -> Dict[str, Any]:
    """Principal axis of a binary mask, with the pixels parametrised by ``t`` in [0, 1] from end A to end B.

    The sign of the axis is fixed (positive x, then positive y) so the same mask always gives the same A/B labelling.
    """
    v, u = np.nonzero(mask)
    if len(u) < MIN_MASK_PIXELS:
        raise StageError(STAGE, f"the mask has only {len(u)} pixels: nothing to evaluate")
    points = np.stack([u, v], axis=1).astype(float)
    centre = points.mean(axis=0)
    evals, evecs = np.linalg.eigh(np.cov((points - centre).T))
    axis = evecs[:, np.argmax(evals)]
    if axis[0] < -1e-9 or (abs(axis[0]) <= 1e-9 and axis[1] < 0):
        axis = -axis
    normal = np.array([-axis[1], axis[0]])
    s = (points - centre) @ axis
    length = float(s.max() - s.min())
    if length < 1.0:
        raise StageError(STAGE, "the mask has no extent along its principal axis")
    t = (s - s.min()) / length
    return {"points": points, "centre": centre, "axis": axis, "normal": normal, "t": t, "length_px": length, "s_min": float(s.min()),
            "end_a": centre + axis * s.min(), "end_b": centre + axis * s.max(), "across": (points - centre) @ normal}


def slice_features(geometry: Dict[str, Any], holes: Sequence[Dict[str, float]], slices: int = SLICES) -> List[Dict[str, Any]]:
    """Per slice: width across the axis and pixel count (relative to the maximum) and whether a hole (finger ring) lies in it."""
    t, across = geometry["t"], geometry["across"]
    edges = np.linspace(0.0, 1.0, slices + 1)
    widths, counts = [], []
    for i in range(slices):
        sel = (t >= edges[i]) & ((t < edges[i + 1]) if i < slices - 1 else (t <= 1.0))
        widths.append(float(np.ptp(across[sel])) if sel.sum() > 1 else 0.0)
        counts.append(float(sel.sum()))
    wmax, cmax = max(max(widths), 1e-9), max(max(counts), 1e-9)
    return [{"slice": i, "t_from": round(float(edges[i]), 2), "t_to": round(float(edges[i + 1]), 2),
             "width_rel": round(widths[i] / wmax, 2), "fill_rel": round(counts[i] / cmax, 2),
             "has_hole": any(h["t_from"] < edges[i + 1] and h["t_to"] > edges[i] for h in holes)} for i in range(slices)]


MIN_HOLE_PIXELS = 12


def mask_holes(mask: np.ndarray, geometry: Dict[str, Any], min_pixels: int = MIN_HOLE_PIXELS) -> List[Dict[str, float]]:
    """Holes of the mask (finger rings!) with the t range they occupy: an objective cue, measured, not guessed.

    Needs scipy; without it no holes are reported (the model still has the image and the profile).
    """
    try:
        from scipy import ndimage
    except ImportError:
        return []
    holes = ndimage.binary_fill_holes(mask) & ~mask
    labels, count = ndimage.label(holes)
    if not count:
        return []
    h, w = mask.shape
    # t of an arbitrary pixel: project on the axis of the geometry (same affine map used for the mask pixels)
    out = []
    total = float(max(mask.sum(), 1))
    for k in range(1, count + 1):
        v, u = np.nonzero(labels == k)
        if len(u) < min_pixels:
            continue
        s = (np.stack([u, v], axis=1).astype(float) - geometry["centre"]) @ geometry["axis"]
        t = (s - geometry["s_min"]) / geometry["length_px"]
        out.append({"t_from": round(float(t.min()), 3), "t_to": round(float(t.max()), 3), "area_rel_to_mask": round(len(u) / total, 3)})
    return sorted(out, key=lambda d: d["t_from"])


def flip_geometry(geometry: Dict[str, Any]) -> Dict[str, Any]:
    """The same mask seen with the axis reversed: A and B swap and t -> 1 - t (used for the second vote)."""
    flipped = dict(geometry)
    flipped.update(t=1.0 - geometry["t"], axis=-geometry["axis"], normal=-geometry["normal"],
                   across=-geometry["across"], end_a=geometry["end_b"], end_b=geometry["end_a"])
    return flipped


def derive_zone(a_ends: float, b_starts: float, margin: float = MARGIN) -> Tuple[float, float]:
    """Grasp zone = what lies between the two end regions, narrowed by ``margin`` on each side."""
    lo, hi = a_ends + margin, b_starts - margin
    if hi <= lo:
        raise StageError(STAGE, f"no grasp zone between the regions (end A region stops at t={a_ends:.2f}, end B region "
                                f"starts at t={b_starts:.2f}, margin {margin}): the instrument has no free shank in this view")
    return lo, hi


def limit_zone(lo: float, hi: float, *, edge: float = EDGE, min_keep: float = MIN_KEEP,
               max_keep: float = MAX_KEEP) -> Tuple[float, float, bool]:
    """Safety limits on the derived zone, applied by CUTTING (never shifting into a region the model excluded):
    stay inside [edge, 1 - edge]; if wider than ``max_keep`` shrink around the centre; if narrower than ``min_keep`` fail."""
    new_lo, new_hi = max(lo, edge), min(hi, 1.0 - edge)
    if new_hi - new_lo > max_keep:
        centre = (new_lo + new_hi) / 2.0
        new_lo, new_hi = centre - max_keep / 2.0, centre + max_keep / 2.0
    if new_hi - new_lo < min_keep:
        raise StageError(STAGE, f"the grasp zone is only {max(new_hi - new_lo, 0.0):.2f} of the length (< {min_keep}): too short "
                                "to give GraspGen a usable cloud")
    return new_lo, new_hi, bool(abs(new_lo - lo) > 1e-9 or abs(new_hi - hi) > 1e-9)


def apply_interval(mask: np.ndarray, geometry: Dict[str, Any], keep_from: float, keep_to: float) -> np.ndarray:
    """New boolean mask with only the pixels whose ``t`` lies in [keep_from, keep_to]."""
    keep = (geometry["t"] >= keep_from) & (geometry["t"] <= keep_to)
    refined = np.zeros(mask.shape, dtype=bool)
    refined[geometry["points"][keep, 1].astype(int), geometry["points"][keep, 0].astype(int)] = True
    return refined


def parse_answer(raw: Dict[str, Any], slices: int = SLICES) -> Dict[str, Any]:
    """Validate one answer (labels in the orientation the model saw). Raises only when it cannot be used at all."""
    if not isinstance(raw, dict):
        raise StageError(STAGE, f"the model answered {type(raw).__name__}, expected a JSON object")
    ok = raw.get("segmentation_ok")
    if not isinstance(ok, bool):
        raise StageError(STAGE, "answer is missing a boolean 'segmentation_ok'")
    answer = {"segmentation_ok": ok, "issues": str(raw.get("issues", "")), "observations": str(raw.get("observations", "")),
              "confidence": raw.get("confidence") if raw.get("confidence") in CONFIDENCES else "unknown", "labels": None}
    if ok:
        labels = raw.get("labels")
        if not isinstance(labels, list) or len(labels) != slices or any(l not in LABELS for l in labels):
            raise StageError(STAGE, f"'labels' must be {slices} values from {LABELS}, got {labels!r}")
        answer["labels"] = list(labels)
    return answer


def end_hints(features: Sequence[Dict[str, Any]], ring_zone: float = 0.4) -> Dict[str, Any]:
    """Where is the handle, judging only by measurements? (normal A->B orientation)

    ``taper``: the working end (blade, jaws, tips) is narrower than the handle end, so the WIDER end is the handle (scalpels,
    scissors, forceps, needle holders: not spatulas or retractors, whose working end is the wide one).
    ``rings``: finger rings (holes) in the outer ``ring_zone`` of one end. If both exist and disagree, neither is used.
    """
    n = len(features)
    w = [f["width_rel"] for f in features]
    wa, wb = float(np.mean(w[:2])), float(np.mean(w[-2:]))
    taper = None
    if min(wa, wb) <= TAPER_RATIO * max(wa, wb):
        taper = "A" if wa > wb else "B"
    holes_a = any(f["has_hole"] for f in features[:int(n * ring_zone)])
    holes_b = any(f["has_hole"] for f in features[n - int(n * ring_zone):])
    rings = "A" if holes_a and not holes_b else ("B" if holes_b and not holes_a else None)
    handle_end = rings or taper
    if rings and taper and rings != taper:
        handle_end = None
    return {"end_width_A": round(wa, 2), "end_width_B": round(wb, 2), "taper_handle_end": taper, "rings_handle_end": rings,
            "handle_end_hint": handle_end}


def fit_regions(votes: Sequence[Sequence[str]], has_hole: Sequence[bool], min_grasp: int = 2,
                handle_end_hint: Optional[str] = None, max_handle: float = MAX_HANDLE, max_blade: float = MAX_BLADE) -> Dict[str, Any]:
    """The consistent split closest to the labels: end region | grasp | end region, one of them handle and the other blade.

    ``votes``: per answer, one label per slice in the normal orientation. Cost of a split = the number of (answer, slice) pairs that
    disagree with the split, plus ``HOLE_PRIOR`` when a slice with a finger ring is not handle (a measured ring is not overruled by the model). Brute force: at most ~70 splits.
    Returns the best split; ``mismatch`` is the share of disagreeing (answer, slice) labels (0 = the labels were already consistent).
    """
    n = len(has_hole)
    best = None
    limit = {"handle": max(1, int(max_handle * n + 1e-9)), "blade": max(1, int(max_blade * n + 1e-9))}
    for first, last in (("handle", "blade"), ("blade", "handle")):
        for a in range(1, min(n - min_grasp - 1, limit[first]) + 1):
            for b in range(min_grasp, n - a):
                c = n - a - b
                if c > limit[last] or a > limit[first]:
                    continue                                   # a region longer than allowed is not a valid split
                pattern = [first] * a + ["grasp"] * b + [last] * c
                mismatch = sum(sum(v[i] != pattern[i] for v in votes) for i in range(n))
                prior = sum(HOLE_PRIOR for i in range(n) if has_hole[i] and pattern[i] != "handle")
                if handle_end_hint and (first == "handle") != (handle_end_hint == "A"):
                    prior += HINT_PRIOR
                key = (mismatch + prior, abs(a - c), first)
                if best is None or key < best[0]:
                    best = (key, first, last, a, b, c, mismatch)
    if best is None:                                        # limits too tight for this number of slices: relax them
        return fit_regions(votes, has_hole, min_grasp, handle_end_hint, 1.0, 1.0)
    _, first, last, a, b, c, mismatch = best
    return {"end_a": first, "end_b": last, "a_slices": a, "grasp_slices": b, "b_slices": c,
            "a_region_ends_at": a / n, "b_region_starts_at": (a + b) / n, "mismatch": mismatch / (n * len(votes)),
            "labels": [first] * a + ["grasp"] * b + [last] * c}


def consensus_fit(votes: Sequence[Sequence[str]], has_hole: Sequence[bool], confidences: Sequence[str] = (),
                  handle_end_hint: Optional[str] = None, max_handle: float = MAX_HANDLE,
                  max_blade: float = MAX_BLADE) -> Dict[str, Any]:
    """Best split over all the answers; if they contradict each other, trust the most self-consistent single answer.

    A small local model sometimes contradicts itself between two views. Instead of refusing, the answer whose labels need the fewest
    corrections to be a consistent split (ties: the more confident one) is used alone. Refuses only if even that one is incoherent.
    ``handle_end_hint`` ('A'/'B', from :func:`end_hints`) decides which end is the handle; ``overruled_model`` says when that changed
    the model's own orientation. ``chosen_vote`` is None when all the answers were merged.
    """
    def best_of(hint):
        merged = fit_regions(votes, has_hole, handle_end_hint=hint, max_handle=max_handle, max_blade=max_blade)
        merged["chosen_vote"] = None
        if merged["mismatch"] <= MAX_MISMATCH or len(votes) == 1:
            return merged
        singles = [fit_regions([v], has_hole, handle_end_hint=hint, max_handle=max_handle, max_blade=max_blade) for v in votes]
        rank = {"high": 0, "medium": 1, "low": 2}
        best = min(range(len(votes)), key=lambda i: (singles[i]["mismatch"], rank.get(confidences[i] if i < len(confidences) else "", 3)))
        chosen = singles[best]
        chosen.update(chosen_vote=best, merged_mismatch=merged["mismatch"])
        return chosen
    fit = best_of(handle_end_hint)
    if handle_end_hint:
        own = best_of(None)
        fit["overruled_model"] = (own["end_a"], own["end_b"]) != (fit["end_a"], fit["end_b"])
    else:
        fit["overruled_model"] = False
    fit["handle_end_hint"] = handle_end_hint
    return fit


# ------------------------------------------------------------------------------------------------ rendering
REGION_COLORS = {"handle": (0, 120, 255), "blade": (255, 60, 60), "grasp": (0, 255, 60)}


def render_view(rgb: np.ndarray, mask: np.ndarray, geometry: Dict[str, Any],
                regions: Optional[Sequence[Tuple[float, float, str]]] = None, slices: int = SLICES) -> Image.Image:
    """Crop around the mask with the A->B axis, the slice boundaries, the slice numbers and the end labels.

    ``regions``: optional (t_from, t_to, kind) with kind in handle / blade / grasp, painted over the mask (overlay for humans).
    """
    v, u = np.nonzero(mask)
    x0, x1, y0, y1 = u.min(), u.max(), v.min(), v.max()
    mx, my = max(int((x1 - x0) * CROP_MARGIN), 20), max(int((y1 - y0) * CROP_MARGIN), 20)
    left, top = max(0, x0 - mx), max(0, y0 - my)
    right, bottom = min(rgb.shape[1], x1 + mx + 1), min(rgb.shape[0], y1 + my + 1)
    view = rgb.copy()
    if regions is None:
        # the model's view: do not hide the instrument under a tint (a thin blade or a knurled grip must stay visible), only outline it
        try:
            from scipy import ndimage
            view[mask & ~ndimage.binary_erosion(mask)] = (255, 170, 0)
        except ImportError:
            pass
    else:
        blend(view, mask, np.array([255, 170, 0]), 0.35)
        for lo, hi, kind in regions:
            blend(view, apply_interval(mask, geometry, lo, hi), np.array(REGION_COLORS[kind]), 0.6)
    crop = Image.fromarray(view[top:bottom, left:right])
    scale = CROP_SIDE_PX / max(crop.size)
    crop = crop.resize((max(1, int(crop.width * scale)), max(1, int(crop.height * scale))), Image.BILINEAR)
    draw = ImageDraw.Draw(crop)

    def to_view(point):
        return ((point[0] - left) * scale, (point[1] - top) * scale)
    a, b = to_view(geometry["end_a"]), to_view(geometry["end_b"])
    draw.line([a, b], fill=(255, 0, 0), width=2)
    along_vec = geometry["end_b"] - geometry["end_a"]
    n = geometry["normal"] * 6
    for k in range(slices + 1):
        p = to_view(geometry["end_a"] + along_vec * k / slices)
        draw.line([(p[0] - n[0], p[1] - n[1]), (p[0] + n[0], p[1] + n[1])], fill=(255, 0, 0), width=2)
    for k in range(slices):
        c = to_view(geometry["end_a"] + along_vec * (k + 0.5) / slices)
        draw.text((c[0] + n[0] * 2.2 - 3, c[1] + n[1] * 2.2 - 5), str(k), fill=(255, 255, 255))
    along = geometry["axis"] * 18
    draw.text((a[0] - along[0] - 4, a[1] - along[1] - 6), "A", fill=(255, 255, 0))
    draw.text((b[0] + along[0] - 4, b[1] + along[1] - 6), "B", fill=(255, 255, 0))
    return crop


def png_base64(image: Image.Image) -> str:
    buffer = io.BytesIO()
    image.save(buffer, format="PNG")
    return base64.b64encode(buffer.getvalue()).decode()


# ------------------------------------------------------------------------------------------------ LLM
def width_steps(features: Sequence[Dict[str, Any]], min_drop: float = 0.2) -> List[Dict[str, Any]]:
    """Abrupt width changes between neighbouring slices: where the neck / the blade / the ring base starts."""
    return [{"between_slices": [features[i]["slice"], features[i + 1]["slice"]], "width_rel": [features[i]["width_rel"], features[i + 1]["width_rel"]]}
            for i in range(len(features) - 1) if abs(features[i]["width_rel"] - features[i + 1]["width_rel"]) >= min_drop]


def build_messages(rules: str, plan: StageReport, seg: StageReport, features: List[Dict[str, Any]],
                   geometry: Dict[str, Any], image_b64: Optional[str]) -> List[Dict[str, Any]]:
    facts = {"operator_instruction": plan.data.get("instruction"), "requested_instrument": plan.data.get("target_instrument"),
             "sam3_confidence": seg.data.get("confidence_score"), "sam3_num_candidates": seg.data.get("num_instances"),
             "mask_pixels": int(len(geometry["t"])), "length_px": round(geometry["length_px"], 1),
             "end_widths_rel (mean width of the two outermost slices; the working end is usually the narrower one)": {
                 "A": round(float(np.mean([f["width_rel"] for f in features[:2]])), 2),
                 "B": round(float(np.mean([f["width_rel"] for f in features[-2:]])), 2)},
             "width_steps (abrupt width changes between neighbouring slices)": width_steps(features),
             "slices_from_end_A_to_end_B (has_hole = a finger ring lies in the slice)": features}
    text = "Valuta questa segmentazione secondo le regole ed etichetta ogni fetta.\n" + json.dumps(facts)
    content: Any = text
    if image_b64:
        content = [{"type": "text", "text": text},
                   {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{image_b64}"}}]
    return [{"role": "system", "content": rules + OUTPUT_CONTRACT}, {"role": "user", "content": content}]


NUM_CTX = 8192            # Ollama's default context (4096) silently drops the START of a long prompt: the rules


def native_chat_url(url: str) -> str:
    """The Ollama native chat endpoint next to an OpenAI-compatible URL (only the native one accepts ``num_ctx`` and ``think``)."""
    return url.replace("/v1/chat/completions", "/api/chat")


def to_native_messages(messages: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """OpenAI-style messages (text or text + data-URL image parts) -> Ollama native messages (``images`` = base64 list)."""
    out = []
    for message in messages:
        content = message["content"]
        if isinstance(content, str):
            out.append({"role": message["role"], "content": content})
            continue
        text = "\n".join(part["text"] for part in content if part["type"] == "text")
        images = [part["image_url"]["url"].split(",", 1)[1] for part in content if part["type"] == "image_url"]
        out.append({"role": message["role"], "content": text, **({"images": images} if images else {})})
    return out


def ollama_payload(messages, model, thinking=False, schema=None):
    """Exact native request, shared by inference and the saved evidence."""
    return {"model": model, "stream": False, "think": bool(thinking), "format": schema or "json",
            "options": {"temperature": 0.0, "num_ctx": NUM_CTX, "num_predict": 6000 if thinking else 1200},
            "messages": to_native_messages(messages)}


def ask_llm(messages: List[Dict[str, Any]], urls: Sequence[str], model: str, timeout_s: float, thinking: bool = False,
            schema: Optional[Dict[str, Any]] = None) -> Tuple[Dict[str, Any], str, str]:
    """POST the chat to the first reachable Ollama; returns (parsed JSON, url, raw text). Raises on any failure.

    Uses the native API: explicit context size (so the rules are never truncated), output constrained by a JSON schema (so it is
    always well-formed and the labels are always from the closed set), and ``think`` on/off
    (a thinking model otherwise spends the whole token budget reasoning; here it is ~5 tokens/s, so it is off by default).
    """
    payload = json.dumps(ollama_payload(messages, model, thinking, schema)).encode()
    errors = []
    for url in urls:
        try:
            request = urllib.request.Request(native_chat_url(url), data=payload, headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(request, timeout=timeout_s) as response:
                reply = json.loads(response.read().decode())
            raw = reply["message"]["content"]
            prompt_tokens = reply.get("prompt_eval_count", 0)
            if prompt_tokens >= NUM_CTX - 1200:
                raise ValueError(f"the prompt uses {prompt_tokens} of {NUM_CTX} context tokens: it may be truncated")
            log.debug("LLM prompt tokens %s, generated %s", prompt_tokens, reply.get("eval_count"))
            return plan_stage.parse_llm_json(raw), url, raw
        except urllib.error.HTTPError as exc:
            detail = exc.read().decode(errors="replace")[:200]
            hint = " (does this model accept images? use --no-image)" if "image" in detail.lower() or exc.code == 400 else ""
            errors.append(f"{url}: HTTP {exc.code} {detail}{hint}")
        except Exception as exc:                                    # unreachable, timeout, malformed JSON
            errors.append(f"{url}: {type(exc).__name__}: {exc}")
    raise StageError(STAGE, f"the LLM '{model}' gave no usable answer ({'; '.join(errors)}). Refinement is fail-closed: start "
                            "Ollama with the model, or skip it explicitly with --no-refine")


# ------------------------------------------------------------------------------------------------ stage
def run(*, plan_path: Optional[str] = None, capture_path: Optional[str] = None, segmentation_path: Optional[str] = None,
        rules_path: Optional[str] = None, model: str = DEFAULT_MODEL, ollama_url: Optional[str] = None,
        timeout_s: float = DEFAULT_TIMEOUT_S, use_image: bool = True, edge: float = EDGE, min_keep: float = MIN_KEEP,
        max_keep: float = MAX_KEEP, margin: float = MARGIN, votes_n: int = VOTES, use_hints: bool = True, max_handle: float = MAX_HANDLE,
        max_blade: float = MAX_BLADE, thinking: bool = False,
        out_dir: Optional[str] = None, report_path: Optional[str] = None, ask=ask_llm) -> StageReport:
    out = paths.output_dir(out_dir)
    plan_file = paths.resolve(plan_path, paths.PLAN, out)
    capture_file = paths.resolve(capture_path, paths.REAL_CAPTURE, out)
    seg_file = paths.resolve(segmentation_path, paths.REAL_SEGMENTATION, out)
    rules_file = Path(rules_path) if rules_path else DEFAULT_RULES
    with stage_run(STAGE, paths.output_report(report_path, REAL_REFINEMENT, out),
                   inputs={"plan": plan_file, "capture": capture_file, "segmentation": seg_file, "rules": rules_file},
                   logger=log) as report:
        if not rules_file.is_file():
            raise StageError(STAGE, f"rules file not found: {rules_file}")
        if not 0 < min_keep <= max_keep < 1 or not 0 <= edge < 0.5 or not 0 <= margin < 0.25 or votes_n not in (1, 2):
            raise StageError(STAGE, "invalid limits: need 0 < min_keep <= max_keep < 1, 0 <= edge < 0.5, 0 <= margin < 0.25, votes 1 or 2")
        plan = StageReport.load(plan_file, expect_stage="plan")
        capture = StageReport.load(capture_file, expect_stage="real_capture")
        seg = StageReport.load(seg_file, expect_stage="real_segmentation")
        rgb = np.array(Image.open(capture.artifact("rgb_png")).convert("RGB"))
        mask = np.array(Image.open(seg.artifact("mask_png")).convert("L")) > 128
        if mask.shape != rgb.shape[:2]:
            raise StageError(STAGE, f"mask {mask.shape} and image {rgb.shape[:2]} (HxW) differ")

        rules = rules_file.read_text(encoding="utf-8")
        geometry = mask_axis(mask)
        holes = mask_holes(mask, geometry)
        normal_features = slice_features(geometry, holes)
        urls = plan_stage.candidate_urls(ollama_url)
        votes, first_url = [], None
        for k in range(votes_n):
            flipped = bool(k % 2)                       # second question: A and B swapped, so position cannot bias the answer
            view_geo = flip_geometry(geometry) if flipped else geometry
            view_holes = [{**h, "t_from": round(1 - h["t_to"], 3), "t_to": round(1 - h["t_from"], 3)} for h in holes] if flipped else holes
            image = render_view(rgb, mask, view_geo)
            messages = build_messages(rules, plan, seg, slice_features(view_geo, view_holes), view_geo,
                                      png_base64(image) if use_image else None)
            prompt_file = out / f"real_refine_prompt_{k + 1:02d}.json"
            write_json(prompt_file, ollama_payload(messages, model, thinking, RESPONSE_SCHEMA))
            image_file = out / f"real_refine_view_{k + 1:02d}.png"
            image.save(image_file)
            report.artifacts[f"prompt_{k + 1:02d}_json"] = str(prompt_file)
            report.artifacts[f"view_{k + 1:02d}_png"] = str(image_file)
            log.info("asking %s (%d/%d%s) to label the %d slices (%d px, rules %s)", model, k + 1, votes_n,
                     ", axis flipped" if flipped else "", SLICES, len(geometry["t"]), rules_file.name)
            raw, url, text = ask(messages, urls, model, timeout_s, thinking, RESPONSE_SCHEMA)
            response_file = out / f"real_refine_response_{k + 1:02d}.json"
            write_json(response_file, {"model": model, "endpoint": url, "raw_text": text, "parsed_response": raw})
            report.artifacts[f"response_{k + 1:02d}_json"] = str(response_file)
            first_url = first_url or url
            answer = parse_answer(raw)
            normal_labels = answer["labels"][::-1] if (flipped and answer["labels"]) else answer["labels"]
            votes.append({"flipped_axis": flipped, "answer": answer, "labels_normal_orientation": normal_labels,
                          "raw_text": text[:3000],
                          "prompt_sha256": hashlib.sha256(json.dumps(messages, sort_keys=True).encode()).hexdigest()})
            log.info("  ok=%s confidence=%s labels(%s)=%s | %s", answer["segmentation_ok"], answer["confidence"],
                     "flipped" if flipped else "A->B", ",".join(l[0] for l in answer["labels"] or []), answer["observations"][:200])
            if answer["confidence"] in ("low", "unknown"):
                report.warn(log, f"the model is not confident about its answer {k + 1}: check real_refined_overlay.png")
        usable = [v for v in votes if v["answer"]["segmentation_ok"]]
        if not usable:
            raise StageError(STAGE, "the model rejected the segmentation in every answer: "
                                    f"{votes[0]['answer']['issues'] or 'no reason given'}. The robot was not planned: check "
                                    "real_segmentation_overlay.png")
        if len(usable) < len(votes):
            report.warn(log, f"{len(votes) - len(usable)} of {len(votes)} answers rejected the segmentation "
                             f"({votes[0]['answer']['issues'] or votes[-1]['answer']['issues']}); using the others")
        hints = end_hints(normal_features) if use_hints else {"handle_end_hint": None}
        fit = consensus_fit([v["labels_normal_orientation"] for v in usable], [f["has_hole"] for f in normal_features],
                            [v["answer"]["confidence"] for v in usable], hints["handle_end_hint"], max_handle, max_blade)
        if fit["overruled_model"]:
            report.warn(log, f"the model put the handle at the narrower end, but the measured shape says the handle is at end "
                             f"{hints['handle_end_hint']} (rings: {hints.get('rings_handle_end')}, taper: {hints.get('taper_handle_end')}): "
                             "using the measured orientation")
        if fit["chosen_vote"] is not None:
            report.warn(log, f"the answers contradict each other ({fit['merged_mismatch']:.0%} of the slice labels disagree): "
                             f"using answer {fit['chosen_vote'] + 1}, the most self-consistent one")
        if fit["mismatch"] > MAX_MISMATCH:
            raise StageError(STAGE, f"the model's labels are too inconsistent: {fit['mismatch']:.0%} of the slice labels disagree with "
                                    "the best handle | grasp | blade split; check real_refined_overlay.png and the rules")
        if fit["mismatch"] > 0:
            report.warn(log, f"{fit['mismatch']:.0%} of the slice labels disagreed with a consistent split and were corrected")
        lo, hi = derive_zone(fit["a_region_ends_at"], fit["b_region_starts_at"], margin)
        applied_from, applied_to, limited = limit_zone(lo, hi, edge=edge, min_keep=min_keep, max_keep=max_keep)
        if limited:
            report.warn(log, f"grasp zone [{lo:.2f}, {hi:.2f}] limited to [{applied_from:.2f}, {applied_to:.2f}] "
                             f"(edge {edge}, width {min_keep}-{max_keep})")
        refined = apply_interval(mask, geometry, applied_from, applied_to)
        if refined.sum() < MIN_MASK_PIXELS:
            raise StageError(STAGE, f"the grasp zone has only {int(refined.sum())} pixels: too few for a point cloud")

        mask_png, overlay_png = out / "real_refined_mask.png", out / "real_refined_overlay.png"
        Image.fromarray(refined.astype(np.uint8) * 255).save(mask_png)
        render_view(rgb, mask, geometry, [(0.0, fit["a_region_ends_at"], fit["end_a"]),
                                          (fit["b_region_starts_at"], 1.0, fit["end_b"]),
                                          (applied_from, applied_to, "grasp")]).save(overlay_png)
        report.artifacts.update(mask_png=str(mask_png), overlay_png=str(overlay_png))
        blade_end = "A" if fit["end_a"] == "blade" else "B"
        report.data = {"model": model, "endpoint": first_url, "used_image": use_image, "thinking": thinking,
                       "rules_file": str(rules_file), "rules_sha256": hashlib.sha256(rules.encode()).hexdigest(),
                       "slices": normal_features, "end_hints": hints, "votes": votes, "fit": fit, "blade_end": blade_end,
                       "handle_end": "B" if blade_end == "A" else "A", "limited": limited, "margin": margin,
                       "applied_keep_from": round(applied_from, 4), "applied_keep_to": round(applied_to, 4),
                       "pixels_before": int(mask.sum()), "pixels_after": int(refined.sum()),
                       "kept_pixel_fraction": round(float(refined.sum() / mask.sum()), 4),
                       "source_mask_sha256": file_sha256(seg.artifact("mask_png")),
                       "capture_rgb_sha256": file_sha256(capture.artifact("rgb_png")),
                       "limits": {"edge": edge, "min_keep": min_keep, "max_keep": max_keep,
                                  "max_handle": max_handle, "max_blade": max_blade}}
        log.info("regions: A=%s (%d slices) | grasp (%d) | B=%s (%d); zone t in [%.2f, %.2f]: %d -> %d px (%.0f%%)",
                 fit["end_a"], fit["a_slices"], fit["grasp_slices"], fit["end_b"], fit["b_slices"], applied_from, applied_to,
                 mask.sum(), refined.sum(), 100 * report.data["kept_pixel_fraction"])
    return report


def main(argv: Optional[List[str]] = None) -> int:
    parser = stage_parser(__doc__.splitlines()[0], config=False)
    parser.add_argument("--plan", default=None)
    parser.add_argument("--capture", default=None)
    parser.add_argument("--segmentation", default=None, help="real_segmentation.json")
    parser.add_argument("--rules", default=None, help=f"Markdown rules for the model (default: {DEFAULT_RULES.name})")
    parser.add_argument("--llm-model", default=DEFAULT_MODEL, help="Ollama model (default %(default)s)")
    parser.add_argument("--ollama-url", default=None)
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT_S, dest="timeout_s")
    parser.add_argument("--no-image", action="store_true", help="send only the numeric profile (text-only models)")
    parser.add_argument("--thinking", action="store_true", help="let a thinking model reason first (slower, may be more careful)")
    parser.add_argument("--votes", type=int, choices=(1, 2), default=VOTES,
                        help="2 (default): ask also with the axis flipped and sum the slice votes; 1: ask once (faster)")
    parser.add_argument("--no-shape-hints", action="store_true",
                        help="do not let the measured shape (rings, narrower working end) decide which end is the handle "
                             "(for spatulas/retractors, whose working end is the wide one)")
    parser.add_argument("--max-blade", type=float, default=MAX_BLADE,
                        help="longest blade region as a fraction of the length (the blade is only the tip); default %(default)s")
    parser.add_argument("--max-handle", type=float, default=MAX_HANDLE, help="longest handle region (default %(default)s)")
    parser.add_argument("--margin", type=float, default=MARGIN, help="gap between the grasp zone and the handle/blade regions")
    parser.add_argument("--edge", type=float, default=EDGE, help="minimum distance of the kept zone from either end")
    parser.add_argument("--min-keep", type=float, default=MIN_KEEP)
    parser.add_argument("--max-keep", type=float, default=MAX_KEEP)
    return run_cli(parser, lambda a: run(plan_path=a.plan, capture_path=a.capture, segmentation_path=a.segmentation,
                                         rules_path=a.rules, model=a.llm_model, ollama_url=a.ollama_url,
                                         timeout_s=a.timeout_s, use_image=not a.no_image, thinking=a.thinking, votes_n=a.votes, use_hints=not a.no_shape_hints, max_blade=a.max_blade, max_handle=a.max_handle, margin=a.margin, edge=a.edge,
                                         min_keep=a.min_keep, max_keep=a.max_keep, out_dir=a.out_dir,
                                         report_path=a.report), argv)


if __name__ == "__main__":
    raise SystemExit(main())
