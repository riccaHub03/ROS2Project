"""Stage ``plan``: natural-language instruction -> structured task plan (Qwen 2.5 via Ollama).

Input : instruction text (CLI/arguments) + environment config (tray aliases)
Output: ``plan.json`` -> data: action, target_instrument, target_keyword, source_tray,
        destination_tray, planner_backend, instruction

Run alone:  python -m pipeline.plan --instruction "Pass me the scalpel from tray 2"
"""

from __future__ import annotations

import json
import logging
import os
import re
import urllib.request
from typing import Any, Dict, List, Optional

from pipeline.common import paths
from pipeline.common.cli import run_cli, stage_parser
from pipeline.common.report import StageError, StageReport, stage_run, write_json
from pipeline.common.scene import Config
from pipeline.config_loader import load_environment_config

STAGE = "plan"
log = logging.getLogger(STAGE)

DEFAULT_INSTRUCTION = "Passami le forbici vascolari posizionate sul vassoio 2 e mettile nel vassoio 1 per la sutura."
OLLAMA_PORT = 11434
OLLAMA_PATH = "/v1/chat/completions"
DEFAULT_MODEL = "qwen2.5:3b"
REQUEST_TIMEOUT_S = 12

SYSTEM_PROMPT = (
    "You are an expert AI surgical robotics task planner.\n"
    "Parse the clinical user instruction and output a STRICT JSON object with these EXACT keys:\n"
    "  - 'action': 'pick_and_place' | 'pick' | 'inspect'\n"
    "  - 'target_instrument': precise English name of the surgical tool (e.g. 'vascular scissors', 'scalpel', 'hemostatic forceps')\n"
    "  - 'target_keyword': single lowercase keyword for file/model matching (e.g. 'scissors', 'scalpel', 'forceps', 'clamp')\n"
    "  - 'source_tray': 'tray_2' (sterile supply tray) or 'tray_1' or 'table'\n"
    "  - 'destination_tray': 'tray_1' (collection tray) or 'tray_2' or 'table'\n\n"
    "Example output:\n"
    "{\n"
    "  \"action\": \"pick_and_place\",\n"
    "  \"target_instrument\": \"vascular scissors\",\n"
    "  \"target_keyword\": \"scissors\",\n"
    "  \"source_tray\": \"tray_2\",\n"
    "  \"destination_tray\": \"tray_1\"\n"
    "}\n"
    "Return ONLY the valid JSON object, without any Markdown code blocks or explanations."
)

# (substring found in the instrument name, canonical keyword)
KEYWORD_ROOTS = [
    ("scalpel", "scalpel"), ("scissor", "scissors"), ("forcep", "forceps"), ("clamp", "clamp"),
    ("needle", "needle"), ("retractor", "retractor"), ("curette", "curette"), ("chisel", "chisel"),
    ("mallet", "mallet"), ("drill", "drill"), ("tweezer", "tweezer"), ("spatula", "spatula"),
    ("raspatory", "raspatory"), ("probe", "probe"), ("mirror", "mirror"), ("gag", "gag"), ("burr", "burr"),
    ("osteotome", "osteotome"), ("speculum", "speculum"), ("marker", "marker"), ("tamper", "tamper"),
    ("bisturi", "scalpel"), ("pinza", "forceps"),
]
STOP_WORDS = {"the", "a", "an", "surgical", "instrument", "tool", "lo", "strumento"}


# --------------------------------------------------------------------------- normalization
def extract_keyword(instrument_name: str) -> str:
    """Clinical keyword (e.g. 'scissors') from a free-form instrument description."""
    lowered = instrument_name.lower()
    for root, keyword in KEYWORD_ROOTS:
        if root in lowered:
            return keyword
    words = [w for w in re.findall(r"\w+", lowered) if w not in STOP_WORDS]
    return words[0] if words else lowered


def normalize_tray(value: Any, default: str, config: Optional[Config] = None) -> str:
    if not value:
        return default
    text = str(value).lower().strip()
    for key, info in (config or {}).get("environment", {}).get("trays", {}).items():
        if key.lower() == text:
            return key
        if any(alias.lower() in text or text in alias.lower() for alias in info.get("alias", [])):
            return key
    if any(k in text for k in ("2", "sinistro", "sterile", "left")):
        return "tray_2"
    if any(k in text for k in ("1", "destro", "decontaminazione", "raccolta", "right")):
        return "tray_1"
    return default


def normalize_action(value: Any) -> str:
    text = str(value or "").lower()
    if any(k in text for k in ("pick", "place", "move", "prendi", "sposta", "passa")):
        return "pick_and_place"
    return "inspect" if "inspect" in text else "pick_and_place"


# --------------------------------------------------------------------------- planner backends
def candidate_urls(explicit: Optional[str]) -> List[str]:
    if explicit:
        return [explicit]
    urls = []
    host = os.environ.get("OLLAMA_HOST")
    if host:
        urls.append(f"http://{host}:{OLLAMA_PORT}{OLLAMA_PATH}")
    # Prefer the local service on native Linux; an unreachable WSL host can
    # otherwise consume a full timeout before the local planner is tried.
    urls += [f"http://{h}:{OLLAMA_PORT}{OLLAMA_PATH}" for h in ("localhost", "127.0.0.1", "172.19.128.1")]
    return list(dict.fromkeys(urls))


def parse_llm_json(raw: str) -> Dict[str, Any]:
    """Strip <think> blocks and Markdown fences, then parse the JSON object."""
    cleaned = re.sub(r"<think>.*?</think>", "", raw, flags=re.DOTALL).strip()
    if cleaned.startswith("```"):
        cleaned = re.sub(r"^```[a-zA-Z0-9_-]*\s*\n?", "", cleaned)
        cleaned = re.sub(r"\s*```$", "", cleaned)
    return json.loads(cleaned)


def ollama_payload(instruction: str, model: str) -> Dict[str, Any]:
    """The request is also saved verbatim for replay and video evidence."""
    return {"model": model, "temperature": 0.0, "max_tokens": 120, "reasoning_effort": "none", "messages": [
        {"role": "system", "content": SYSTEM_PROMPT}, {"role": "user", "content": instruction}]}


def query_ollama(instruction: str, urls: List[str], model: str,
                 timeout_s: float = REQUEST_TIMEOUT_S, response_callback=None) -> tuple[Optional[Dict[str, Any]], Optional[str]]:
    # reasoning_effort "none": thinking models (Qwen 3.5) would otherwise spend max_tokens on hidden reasoning and answer nothing.
    payload = json.dumps(ollama_payload(instruction, model)).encode()
    for url in urls:
        try:
            request = urllib.request.Request(url, data=payload, headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(request, timeout=timeout_s) as resp:
                content = json.loads(resp.read().decode())["choices"][0]["message"]["content"]
            if response_callback is not None:
                response_callback(content, url)
            return parse_llm_json(content.strip()), url
        except Exception as exc:  # network or malformed answer: try the next candidate
            log.debug("Ollama at %s unusable: %s", url, exc)
    return None, None


TRAY_MENTION = re.compile(r"(?:^|\W)(?:(\w+)\s+)?(?:vassoio|tray)\s*_?([12])\b")
SOURCE_WORDS = {"dal", "dalla", "da", "from", "sul", "sulla", "on"}
DESTINATION_WORDS = {"nel", "nella", "al", "alla", "in", "into", "to", "verso"}


def parse_trays(instruction: str) -> tuple[str, str]:
    """(source, destination) tray from phrases like 'dal vassoio 1 al vassoio 2' / 'from tray 2 to tray 1'.

    A tray is the source after from/da/sul/on and the destination after to/nel/al/in; unmarked
    mentions are assigned in order (first source, then destination). The other tray is inferred
    when only one is named; without any mention the default is tray_2 -> tray_1.
    """
    source = destination = None
    unmarked = []
    for word, number in TRAY_MENTION.findall(instruction.lower()):
        tray = f"tray_{number}"
        if word in SOURCE_WORDS and source is None:
            source = tray
        elif word in DESTINATION_WORDS and destination is None:
            destination = tray
        else:
            unmarked.append(tray)
    for tray in unmarked:
        if source is None:
            source = tray
        elif destination is None:
            destination = tray
    other = {"tray_1": "tray_2", "tray_2": "tray_1"}
    if source is None and destination is None:
        return "tray_2", "tray_1"
    if source is None:
        source = other[destination]
    if destination is None:
        destination = other[source]
    return source, destination


def deterministic_plan(instruction: str) -> Dict[str, str]:
    """Keyword-based fallback used offline or when no Ollama server answers."""
    text = instruction.lower()
    if "bisturi" in text or "scalpel" in text:
        tool, keyword = "scalpel", "scalpel"
    elif "pinza" in text or "forceps" in text:
        tool, keyword = "hemostatic forceps", "forceps"
    else:
        tool, keyword = "vascular scissors", "scissors"
    source, destination = parse_trays(instruction)
    return {"action": "pick_and_place", "target_instrument": tool, "target_keyword": keyword,
            "source_tray": source, "destination_tray": destination}


def validate_task(task, config, expected_instrument=None):
    """Strict LLM mode: the answer must be a complete, consistent pick-and-place task (no silent normalization)."""
    if not isinstance(task, dict):
        raise StageError(STAGE, "LLM response must be a JSON object")
    keys = ("action", "target_instrument", "target_keyword", "source_tray", "destination_tray")
    if any(not isinstance(task.get(k), str) or not task[k].strip() for k in keys):
        raise StageError(STAGE, "LLM response requires nonempty strings: " + ", ".join(keys))
    if task["action"] != "pick_and_place":
        raise StageError(STAGE, "only action=pick_and_place is supported")
    trays = config["environment"]["trays"]
    if any(task[k] not in trays for k in ("source_tray", "destination_tray")):
        raise StageError(STAGE, "LLM selected an unknown tray; automatic normalization disabled")
    if task["source_tray"] == task["destination_tray"]:
        raise StageError(STAGE, "Source and destination must differ")
    if expected_instrument and task["target_instrument"].strip().casefold() != expected_instrument.casefold():
        raise StageError(STAGE, f"Scene contains {expected_instrument!r}, but LLM selected {task['target_instrument']!r}")
    if task["target_keyword"].strip().casefold() != extract_keyword(task["target_instrument"]):
        raise StageError(STAGE, "LLM keyword does not match the selected instrument")


# --------------------------------------------------------------------------- stage
def run(instruction: str = DEFAULT_INSTRUCTION, *, tool_hint: Optional[str] = None,
        ollama_url: Optional[str] = None, model: str = DEFAULT_MODEL, offline: bool = False,
        config_path: Optional[str] = None, out_dir: Optional[str] = None,
        report_path: Optional[str] = None, require_llm: bool = False,
        expected_instrument: Optional[str] = None, timeout_s: float = REQUEST_TIMEOUT_S) -> StageReport:
    out = paths.output_report(report_path, paths.PLAN, out_dir)
    with stage_run(STAGE, out, inputs={"config": config_path}, logger=log) as report:
        log.info("instruction: %r%s", instruction, f" (tool hint: {tool_hint})" if tool_hint else "")
        if require_llm and (offline or tool_hint):
            raise StageError(STAGE, "Strict LLM mode forbids offline planning and tool overrides")
        query = instruction
        if require_llm and expected_instrument:
            query += (f"\nScene context: the only available instrument is {expected_instrument!r}. "
                      "Use its exact name when it matches the request; do not substitute it for another requested tool.")
        if not offline:
            prompt_file = write_json(out.parent / "plan_prompt.json", ollama_payload(query, model))
            report.artifacts["prompt_json"] = str(prompt_file)
        responses = []

        def save_response(content, endpoint):
            responses.append({"endpoint": endpoint, "raw_text": content})
            response_file = write_json(out.parent / "plan_responses.json", responses)
            report.artifacts["responses_json"] = str(response_file)

        parsed, url = (None, None) if offline else query_ollama(query, candidate_urls(ollama_url), model,
                                                             timeout_s=timeout_s, response_callback=save_response)
        if require_llm and (parsed is None or not url):
            raise StageError(STAGE, "Ollama unavailable or invalid response; deterministic fallback disabled")
        if require_llm:
            validate_task(parsed, load_environment_config(config_path), expected_instrument)
        if parsed is None:
            log.warning("deterministic parser in use (%s)", "offline requested" if offline else "no Ollama server reachable")
            parsed = deterministic_plan(instruction)
        else:
            log.info("LLM answer from %s", url)

        instrument = str(tool_hint or parsed.get("target_instrument") or "vascular scissors").strip()
        keyword = str(parsed.get("target_keyword", "")).strip().lower()
        if not keyword or (keyword == "scissors" and "scissor" not in instrument.lower()):
            keyword = extract_keyword(instrument)

        config = load_environment_config(config_path)
        source_tray = normalize_tray(parsed.get("source_tray"), "tray_2", config)
        destination_tray = normalize_tray(parsed.get("destination_tray"), "tray_1", config)
        action = normalize_action(parsed.get("action"))
        if action == "pick_and_place" and source_tray == destination_tray:
            raise StageError(STAGE, f"source and destination tray are both '{source_tray}': "
                                    f"check the instruction {instruction!r}")
        report.data = {
            "instruction": instruction,
            "action": action,
            "target_instrument": instrument,
            "target_keyword": keyword,
            "source_tray": source_tray,
            "destination_tray": destination_tray,
            "planner_backend": "ollama" if url else "deterministic_parser",
            "planner_model": model if url else None,
            "planner_endpoint": url,
        }
        log.info("plan: %s", report.data)
    return report


def main(argv: Optional[List[str]] = None) -> int:
    parser = stage_parser(__doc__.splitlines()[0])
    parser.add_argument("--instruction", default=DEFAULT_INSTRUCTION, help="Operator command in natural language")
    parser.add_argument("--tool", default=None, help="Force the target instrument name (overrides the LLM)")
    parser.add_argument("--offline", action="store_true", help="Skip Ollama, use the deterministic parser")
    parser.add_argument("--ollama-url", default=None)
    parser.add_argument("--model", default=DEFAULT_MODEL)
    return run_cli(parser, lambda a: run(a.instruction, tool_hint=a.tool, ollama_url=a.ollama_url, model=a.model,
                                         offline=a.offline, config_path=a.config, out_dir=a.out_dir,
                                         report_path=a.report), argv)


if __name__ == "__main__":
    raise SystemExit(main())
