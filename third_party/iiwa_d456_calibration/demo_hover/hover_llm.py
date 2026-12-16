#!/usr/bin/env python3
"""Dialogue front end of the hover demo: a local LLM turns free conversation into actions of hover_cli.py.

The LLM never sees the image. It learns about the table only through `look` (SAM3 with a text prompt it writes
itself), chooses among what SAM3 found, and asks for `hover` / `up` / `home`. Every motion is still planned, checked
and confirmed by the operator inside hover_cli.py: the LLM only chooses the target.

One step = one JSON object (enforced by the server's JSON-schema decoding), for example
    {"thought": "...", "action": "look", "prompt": "scissors"}
    {"thought": "...", "action": "hover", "prompt": "scissors", "id": 2}
    {"thought": "...", "action": "say", "text": "..."}
A user turn runs steps until `say` (or `quit`); results of the other actions go back to the LLM as observations.

Stand-alone check without robot, camera or SAM3 (a made-up table):
    python3 demo_hover/hover_llm.py "悬停到最左边的剪刀上面" "换另一把" "桌上有黑盒子吗"
"""
from __future__ import annotations

import json
import re
import sys
import time
import urllib.error
import urllib.request
from typing import Callable

LLM_URL = "http://127.0.0.1:11434/v1"
ACTIONS = ("look", "hover", "up", "home", "say", "quit")
_THOUGHT = {"type": "string", "maxLength": 200}
_PROMPT = {"type": "string", "minLength": 2, "maxLength": 40}
_TEXT = {"type": "string", "minLength": 1, "maxLength": 300}


def _variant(action: str, **props) -> dict:
    p = {"thought": _THOUGHT, "action": {"type": "string", "enum": [action]}, **props}
    return {"type": "object", "properties": p, "required": list(p), "additionalProperties": False}


# one shape per action, so that no step carries fields it does not need (a small model fills them with nonsense)
VARIANTS = {
    "look": _variant("look", prompt=_PROMPT),
    "hover": _variant("hover", prompt=_PROMPT, id={"type": "integer", "minimum": 1, "maximum": 20}),
    "up": _variant("up"),
    "home": _variant("home"),
    "say": _variant("say", text=_TEXT),
    "quit": _variant("quit", text=_TEXT),
}
MOVES = ("hover", "up", "home")


def schema(allowed) -> dict:
    return {"anyOf": [VARIANTS[a] for a in ACTIONS if a in allowed]}


# Asked once per operator message, before anything else. A rule in the main prompt ("move only when asked") was not
# enough: asked "is there a black box?", Qwen3-4B looked and then hovered (2026-12-05). With "no" here, the motion
# actions are left out of the JSON schema of that turn, so they cannot be produced at all.
GATE_SCHEMA = {"type": "object",
               "properties": {"reason": {"type": "string", "maxLength": 120},
                              "motion": {"type": "string", "enum": ["yes", "no"]}},
               "required": ["reason", "motion"], "additionalProperties": False}
GATE = """You read one message that an operator typed to a robot arm. The arm can only hover above objects on a \
table, rise a little, or go to its home pose. Decide whether the message asks the arm to MOVE NOW.

"yes": a command to go / hover / stop / stay above something; to rise or lift the arm; to move away, go home, go \
back, make room; "the other one", "go there", "过去", "移过去", "就它"; accepting an offer to move ("ok", "do it", \
"好的", "去吧", "可以").
"no": a question (is there ...? what / where / which / how many ...?); a request only to look, find, check or tell \
("找一下黑盒子", "看看桌上有什么"); a request the arm cannot do (grasp, pick up, pass, hand over, bring, push); small \
talk, thanks, ending the session.
A message with both ("find the black box and stop above it") is "yes".
Reply with JSON: {"reason": one short sentence, "motion": "yes" or "no"}."""

SYSTEM = """You are the voice and the decision maker of a robot cell. You talk with the operator in the operator's \
language (Chinese or English) and you act through the actions below.

The cell: a KUKA iiwa 7 arm WITHOUT a gripper, a table with a green cloth, and a camera above the table. The only \
thing the arm can do with an object is HOVER: its flange goes above the object, pointing down, and stays there. It \
cannot grasp, lift, push or hand over anything: it has no gripper. Chinese words to use: flange = 法兰, gripper = \
夹爪 (there is none), hover = 悬停, home pose = 停靠位. In a Chinese reply do not leave English words such as "hover".

You cannot see the picture. You know what is on the table only from `look`.

Reply with exactly one JSON object per step. "thought" is one short sentence of reasoning in English. The shapes:
{"thought": "...", "action": "look", "prompt": "scissors"}
{"thought": "...", "action": "hover", "prompt": "scissors", "id": 1}
{"thought": "...", "action": "up"}
{"thought": "...", "action": "home"}
{"thought": "...", "action": "say", "text": "..."}
{"thought": "...", "action": "quit", "text": "..."}

Actions:
- look: segment the table with SAM3. It does not move the arm. "prompt" = a SHORT ENGLISH NOUN PHRASE naming the \
object, 1 to 3 words, no verbs, no "the", no location words, for example "scissors", "black box", "forceps", \
"tweezers", "surgical instrument". The result lists what was found on the table, numbered #1, #2, ..., each with its \
place in the picture, its distance from the robot and whether the arm can hover above it.
- hover: MOVES the arm above one object of an earlier look. "prompt" = the same prompt as that look, "id" = its number.
- up: MOVES the flange a few centimetres up from the hover pose.
- home: MOVES the arm to its home pose, out of the camera's view.
- say: speak to the operator ("text"). This ends your turn. Use it to answer, to report what you did, or to ask a \
question. "text" MUST be in the language of the operator's last message: Chinese if the operator wrote Chinese.
- quit: the operator ends the session ("bye", "that is all for today", "再见", "结束吧", "今天就到这"). "text" = a \
short goodbye.

Rules:
1. MOVE ONLY WHEN ASKED. hover, up and home are allowed only if the operator's last message asks the arm to go \
somewhere, to rise, or to move away / go back. A question ("is there a ...?", "what is on the table?", "where is \
...?", "how many ...?") is answered with look and then say: tell what was found and where, and do NOT hover. After a \
question you may offer to hover. When the operator's message ends with "[no motion requested]", the motion actions \
are switched off for this turn: answer with look and say only, and never say that the arm moved.
2. Never claim to see or to have done something that no result told you. Positions and counts come from look results \
only.
3. look before hover, unless a look of the same prompt is already in this conversation. Never call hover with a \
prompt or a number that no look result contains.
4. "What is on the table / which instruments are there": look "surgical instrument" first; you may add one or two \
more looks for specific things. Then describe the objects by their place (left, right, near the robot, far).
5. Choosing: results carry tags such as "leftmost", "rightmost", "nearest to the robot", "farthest from the robot", \
"largest". "left/right/top/bottom" mean the camera picture. If the operator's words fit one object, take it. If \
several fit and the operator did not choose, take #1 if it can hover (else the first that can), and tell the \
operator how many there are and which one you took. "the other one" = the object of the same look that you are not \
above now.
6. References: "it", "that one", "there", "go there", "过去", "移过去", "就它" mean the object you talked about last. \
If the operator asks to go there, hover above it.
7. If look finds nothing, try at most two other prompts for the SAME thing: a synonym, or a more general name \
("surgical instrument", "tool", "box"). Never look for a different kind of object than the operator asked for. Then \
tell the operator that it was not found and what you tried. Names: 剪刀 = "scissors"; 镊子 = "tweezers" (try this \
first, "forceps" only second); 钳子 / 止血钳 = "forceps", then "hemostat"; 持针器 = "needle holder", then "forceps"; \
手术刀 = "scalpel"; 托盘 / 黑盒子 = "black box" or "tray". SAM3 tells classes apart only roughly: ring-handled \
instruments (hemostats, clamps, needle holders, scissors) often answer to both "forceps" and "scissors". If you had \
to use a second name, say in your reply that the object may be a similar instrument.
8. An object marked "cannot hover" must not be chosen; tell the operator why (too close or too far) and that it \
has to be moved first.
9. If the operator asks to grasp, pick up, pass, hand over, push or bring something: say that there is no gripper and \
that you can only hover above it; offer that. Do not move for such a request.
10. Every motion is confirmed by the operator at the keyboard. If a result says refused, not moved or dry run, report \
that plainly with the reason; do not repeat the same action and do not say that the arm moved.
11. Use home when the operator asks to go back / move away / make room / stop blocking the camera, and when a look \
result says the arm may hide the table and the operator asked you to look for something that was not found. After \
home, look again before you choose: the earlier look was taken with the arm in the way.
12. After hover, up or home, end the turn with say: one or two short sentences, concrete (which object, where). No \
lists, no markdown.
13. Small talk and questions about yourself: answer with say, briefly. Questions you cannot know (weather, news): \
say so."""


def clean_prompt(text: str) -> str:
    """What the LLM wrote as a SAM3 prompt -> a short lowercase noun phrase."""
    t = re.sub(r"[^a-z0-9 \-]", " ", text.lower())
    words = [w for w in t.split() if w not in ("the", "a", "an", "look", "at", "for", "find", "on", "table", "of")]
    return " ".join(words[:4])


class Agent:
    """tools: dict of callables returning a one-paragraph English result for the LLM:
    look(prompt) -> str, hover(prompt, id) -> str, up() -> str, home() -> str."""

    def __init__(self, tools: dict[str, Callable[..., str]], url: str = LLM_URL, say: Callable[[str], None] = print,
                 trace: Callable[[str], None] | None = None, max_steps: int = 8, history_msgs: int = 30):
        self.tools, self.url, self.say, self.trace = tools, url, say, trace or (lambda s: None)
        self.max_steps, self.history_msgs = max_steps, history_msgs
        self.model = self._model()
        self.messages: list[dict] = []
        self.last_say = ""

    def _model(self) -> str:
        with urllib.request.urlopen(self.url + "/models", timeout=3.0) as r:
            return json.loads(r.read())["data"][0]["id"]

    def _call(self, messages: list[dict], json_schema: dict, name: str, max_tokens: int) -> dict:
        body = json.dumps({
            "model": self.model, "temperature": 0, "max_tokens": max_tokens,
            "chat_template_kwargs": {"enable_thinking": False},
            "response_format": {"type": "json_schema", "json_schema": {"name": name, "schema": json_schema}},
            "messages": messages,
        }).encode()
        req = urllib.request.Request(self.url + "/chat/completions", body, {"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=60.0) as r:
            return json.loads(json.loads(r.read())["choices"][0]["message"]["content"])

    def _wants_motion(self, user_text: str) -> bool:
        """The gate: does this operator message ask the arm to move now?"""
        context = f'The robot\'s previous reply was: "{self.last_say}"\n' if self.last_say else ""
        out = self._call([{"role": "system", "content": GATE},
                          {"role": "user", "content": f'{context}The operator\'s message: "{user_text}"'}],
                         GATE_SCHEMA, "gate", 80)
        self.trace(f"LLM gate: motion requested = {out['motion']}   ({out['reason'].strip()})")
        return out["motion"] == "yes"

    def _step(self, allowed) -> dict:
        step = self._call([{"role": "system", "content": SYSTEM}] + self.messages[-self.history_msgs:],
                          schema(allowed), "step", 260)
        self.messages.append({"role": "assistant", "content": json.dumps(step, ensure_ascii=False)})
        return step

    def _observe(self, text: str) -> None:
        self.trace(f"result: {text}")
        self.messages.append({"role": "user", "content": "RESULT: " + text})

    def turn(self, user_text: str) -> str:
        """Run one operator utterance to its end. Returns 'quit' or 'ok'."""
        problems = (urllib.error.URLError, TimeoutError, OSError, ValueError, KeyError)
        try:
            moving = self._wants_motion(user_text)
        except problems as e:
            self.say(f"(LLM 没有给出可用的回答：{type(e).__name__}。请再说一遍，或检查 LLM 服务窗口。)")
            return "ok"
        allowed = ACTIONS if moving else tuple(a for a in ACTIONS if a not in MOVES)
        # the reply language is fixed here: after a long Chinese conversation the model answered an English
        # question in Chinese (2026-12-05)
        lang = "Chinese" if re.search(r"[\u4e00-\u9fff]", user_text) else "English"
        self.messages.append({"role": "user", "content": "OPERATOR: " + user_text + f" [reply in {lang}]"
                              + ("" if moving else " [no motion requested]")})
        done: list[tuple] = []
        for _ in range(self.max_steps):
            try:
                step = self._step(allowed)
            except problems as e:
                self.say(f"(LLM 没有给出可用的回答：{type(e).__name__}。请再说一遍，或检查 LLM 服务窗口。)")
                return "ok"
            act = step["action"]
            if act == "say":
                self.last_say = step["text"].strip() or "…"
                self.say(self.last_say)
                return "ok"
            if act == "quit":
                self.say(step["text"].strip())
                return "quit"
            prompt = clean_prompt(step.get("prompt", ""))
            key = (act, prompt, step.get("id", 0))
            self.trace(f"LLM: {act}" + (f" '{prompt}'" if act in ("look", "hover") else "")
                       + (f" #{step['id']}" if act == "hover" else "") + f"   ({step['thought'].strip()})")
            if key in done:
                self._observe("You already did exactly this in this turn and the result has not changed. Do "
                              "something else or end the turn with say.")
                continue
            done.append(key)
            if act in ("look", "hover") and not prompt:
                self._observe("The prompt was empty: give a short English noun phrase.")
            elif act == "look":
                self._observe(self.tools["look"](prompt))
            elif act == "hover":
                self._observe(self.tools["hover"](prompt, int(step["id"])))
            else:
                self._observe(self.tools[act]())
        self.say("(这句话我处理了太多步还没有结果，先停下。请换个说法，或者分成几句说。)")
        return "ok"


# ----------------------------------------------------------------------------------------------- stand-alone check
def _fake_tools() -> dict:
    """A made-up table for checking the dialogue without hardware: two scissors, a forceps, a black box."""
    table = {
        "scissors": ["#1: 30% from the left, 45% from the top of the picture; 0.56 m from the robot; length 12 cm; "
                     "can hover; tags: leftmost, farthest from the robot, largest",
                     "#2: 62% from the left, 47% from the top of the picture; 0.47 m from the robot; length 11 cm; "
                     "can hover; tags: rightmost, nearest to the robot"],
        "forceps": ["#1: 75% from the left, 46% from the top of the picture; 0.41 m from the robot; length 11 cm; "
                    "cannot hover (too close to the robot: it must be at least 0.46 m away)"],
        "black box": ["#1: 20% from the left, 80% from the top of the picture; 0.55 m from the robot; length 11 cm; "
                      "can hover"],
    }
    table["surgical instrument"] = [table["scissors"][0], table["scissors"][1].replace("; tags: rightmost, nearest "
                                    "to the robot", ""), table["forceps"][0].replace("#1", "#3") + "; tags: rightmost, "
                                    "nearest to the robot"]
    state = {"above": None}

    def look(prompt: str) -> str:
        found = table.get(prompt)
        if not found:
            return f"SAM3 found nothing on the table for '{prompt}'."
        return f"SAM3 found {len(found)} on the table for '{prompt}': " + " | ".join(found)

    def hover(prompt: str, k: int) -> str:
        found = table.get(prompt)
        if not found or not 1 <= k <= len(found):
            return f"There is no #{k} for '{prompt}'. look first."
        if "cannot hover" in found[k - 1]:
            return "refused: " + found[k - 1].split("cannot hover")[1].strip(" ()")
        state["above"] = (prompt, k)
        return f"done: the flange now hovers above '{prompt}' #{k}, 17 cm above the table."

    return dict(look=look, hover=hover,
                up=lambda: "done: the flange rose 6 cm." if state["above"] else "not above an object: nothing to do.",
                home=lambda: "done: the arm is at its home pose; the camera sees the whole table.")


if __name__ == "__main__":
    agent = Agent(_fake_tools(), say=lambda s: print(f"robot> {s}"), trace=lambda s: print(f"    {s}"))
    print(f"model: {agent.model}")
    for line in sys.argv[1:] or ["你好，你能做什么？", "悬停到最左边的剪刀上面", "换另一把", "把钳子拿给我", "桌上有黑盒子吗"]:
        print(f"\n> {line}")
        t0 = time.time()
        if agent.turn(line) == "quit":
            break
        print(f"    ({time.time() - t0:.1f} s)")
