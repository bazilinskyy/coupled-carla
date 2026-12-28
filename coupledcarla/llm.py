"""One way to talk to many language models, for the scene assistant (assistant.py): a model on this computer or in the
lab, or a service with a key.

  service      what it is                                                        key in `secret`
  ollama       models of an Ollama on this computer (config: assistant_ollama)     none
  local        any server with the OpenAI chat API: vLLM, LM Studio, llama.cpp     assistant_server_api_key, if it wants one
               (config: assistant_server, e.g. http://127.0.0.1:8000/v1)
  claude       Anthropic, through its own package                                  anthropic_api_key
  openai       OpenAI                                                            openai_api_key
  gemini       Google                                                            gemini_api_key
  mistral      Mistral                                                           mistral_api_key
  openrouter   OpenRouter, many companies' models with one key                     openrouter_api_key

A model is written service:model, e.g. ollama:qwen3.8:27b or openai:gpt-6.2-sol; the service alone takes its usual model.
attach() tries a key or an address with a small question and keeps it only when the model answers with a tool: the
page's Models window and `python -m coupledcarla.assistant --connect SERVICE` use it.
Keys go to their own service only, and only the keys of this project are used, never one that happens to be in the
environment for another program.

The conversation is kept in one plain form that every service can be given, so that the model can be changed halfway:
  {"role": "user", "text"} | {"role": "assistant", "text", "calls": [Call], "by", "raw"} |
  {"role": "tools", "results": [{"id", "name", "text", "png" or None, "error"}]}
`raw` is the reply as its own service gave it: that service gets it back unchanged (reasoning and signatures included),
others get the plain form.
"""
import base64
import json
import re
import socket
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from urllib.parse import urlparse

import requests

from .settings import ENV, HOW, drop_secret, get_config, get_secret, merge_secrets, set_config

MAX_TOKENS = 16000
LOCAL_CONTEXT = 32768        # tokens; Ollama's own default (4096 on a GPU under 24 GB) does not even hold the tools
LOCAL_MAX_TOKENS = 6000
CHARS_PER_TOKEN = 3.0        # careful: JSON and other languages than English take more tokens than plain English
CLAUDE_PRICES = {"claude-opus-5-6": (4.0, 5.0, 0.2, 20.0), "claude-opus-5-5": (4.0, 5.0, 0.2, 20.0)}  # $ per million
#                                      tokens: input, written to the cache, read from the cache, output (2026-12)
NOT_CHAT = re.compile(r"embed|whisper|tts|audio|realtime|image|dall|moderation|transcri|rerank|ocr|speech|video|sora|"
                      r"imagen|veo|lyria|search|clip|instruct-0914|babbage|davinci|deep-research|codex", re.I)


NONE = "There is no language model yet."


class Problem(Exception):
    """Something the person should read, in plain words."""


@dataclass
class Call:
    id: str
    name: str
    input: dict | None                   # None: the model wrote something that is not JSON


@dataclass
class Reply:
    text: str = ""
    calls: list = field(default_factory=list)
    stop: str = "done"                    # done | calls | refusal | length | anything else the service says
    raw: object = None
    cost: float | None = None               # dollars, None when the price is not known


def _args(value):
    if isinstance(value, dict):
        return value
    try:
        got = json.loads(value or "{}")
    except (TypeError, ValueError):
        return None
    return got if isinstance(got, dict) else None


def _data_url(png):
    return "data:image/png;base64," + base64.standard_b64encode(png).decode("ascii")


def _said(result):
    return ("Error: " if result["error"] else "") + result["text"]


def fit(history, tokens, reserve):
    """The history for a model with a small memory: of older tool results only the start is kept, oldest first, and
    only the newest picture, until it fits in `tokens` less `reserve` (instructions, tools and the answer)."""
    out = [dict(m, results=[dict(r) for r in m["results"]]) if m["role"] == "tools" else m for m in history]
    results = [r for m in out if m["role"] == "tools" for r in m["results"]]
    for r in [r for r in results if r.get("png")][:-1]:
        r["png"], r["text"] = None, r["text"] + " (an older picture, left out)"

    def size():
        n = 0
        for m in out:
            if m["role"] == "tools":
                n += sum(len(r["text"]) + (4500 if r.get("png") else 0) for r in m["results"])
            else:
                n += len(m["text"]) + sum(len(json.dumps(c.input)) + 60 for c in m.get("calls", ()))
        return n / CHARS_PER_TOKEN
    newest = next((m["results"] for m in reversed(out) if m["role"] == "tools"), [])
    for r in results:
        if size() <= tokens - reserve:
            break
        if len(r["text"]) > 300 and not any(r is x for x in newest):
            r["text"] = r["text"][:200] + " ... (older result, shortened; ask again if you need it)"
    if size() > tokens - reserve:
        raise Problem("This conversation has become too long for this model. Save the scene, or choose a model with a "
                      "larger memory and go on.")
    return out


class Http:
    """What the services reached with plain requests share."""
    vision = True

    def __init__(self, service, model, base, key=None, timeout=600, session=None):
        self.service, self.model, self.base, self.key = service, model, base.rstrip("/"), key
        self.timeout, self.session = timeout, session or requests.Session()
        self.session.trust_env = False          # no ~/.netrc login sent along

    @property
    def by(self):
        return f"{self.service}:{self.model}"

    @property
    def name(self):
        return SERVICES[self.service]["name"]

    def call(self, method, path, body=None, timeout=None):
        head = {"Authorization": f"Bearer {self.key}"} if self.key else {}
        try:
            r = self.session.request(method, self.base + path, json=body, headers=head, allow_redirects=False,
                                     timeout=(5, timeout or self.timeout))
        except requests.Timeout:
            raise Problem(f"{self.name} took too long. Send it again, or choose a smaller model.") from None
        except requests.RequestException:
            raise Problem(f"{self.name} cannot be reached at {self.base}. Is it running, or is the internet "
                          f"connection down?") from None
        if r.status_code != 200:
            raise HttpProblem(self.name, r)
        try:
            return r.json()
        except ValueError:
            raise Problem(f"{self.name} gave an answer that is not JSON.") from None


class HttpProblem(Problem):
    def __init__(self, name, r):
        self.status = r.status_code
        try:
            e = r.json()
            e = e[0] if isinstance(e, list) and e else e
            e = e.get("error", e.get("message", e)) if isinstance(e, dict) else e
            said = str(e.get("message", e) if isinstance(e, dict) else e)
        except ValueError:
            said = r.text
        self.said = " ".join(said.split())[:300]
        if self.status == 400 and re.search(r"valid api.?key|api.?key not valid", said, re.I):
            self.status = 401                    # Google's way to say it
        super().__init__({401: f"{name} did not accept the key.", 403: f"This key may not use the model ({self.said}).",
                          404: f"{name} does not have this model ({self.said}).",
                          429: f"{name} takes no more requests at the moment, or the credit is used up ({self.said})."}
                         .get(self.status, f"{name} did not accept the request ({self.status}: {self.said})."
                              if self.status < 500 else f"{name} has a problem ({self.status}). Try again later."))


class Chat(Http):
    """The OpenAI chat completions API, which most servers and services speak."""
    context = None                       # tokens, when small

    def _messages(self, system, history):
        out = [{"role": "system", "content": system}]
        for m in history:
            if m["role"] == "user":
                out.append({"role": "user", "content": m["text"]})
            elif m["role"] == "assistant":
                if m.get("by") == self.by and m.get("raw") is not None:
                    out.append(m["raw"])
                    continue
                calls = [{"id": c.id, "type": "function", "function": {
                    "name": c.name, "arguments": json.dumps(c.input or {}, ensure_ascii=False)}} for c in m["calls"]]
                out.append({"role": "assistant", "content": m["text"] or None if calls else m["text"],
                            **({"tool_calls": calls} if calls else {})})
            else:
                out += [{"role": "tool", "tool_call_id": r["id"], "content": _said(r)} for r in m["results"]]
                pics = [r["png"] for r in m["results"] if r.get("png")] if self.vision else []
                if pics:                 # a tool's answer can only be text here
                    out.append({"role": "user", "content": [{"type": "text", "text": "(The picture you asked for.)"}] +
                                [{"type": "image_url", "image_url": {"url": _data_url(p)}} for p in pics]})
        return out

    def _body(self, system, tools, history):
        limit = MAX_TOKENS
        if self.context:
            limit = min(LOCAL_MAX_TOKENS, self.context // 4)
            history = fit(history, self.context, limit + (len(system) + len(json.dumps(tools))) / CHARS_PER_TOKEN)
        return {"model": self.model, "messages": self._messages(system, history), "max_tokens": limit,
                "tools": [{"type": "function", "function": {"name": t["name"], "description": t["description"],
                                                            "parameters": t["input_schema"]}} for t in tools]}

    def ask(self, system, tools, history):
        try:
            got = self.call("POST", "/chat/completions", self._body(system, tools, history))
        except HttpProblem as e:
            pics = any(r.get("png") for m in history if m["role"] == "tools" for r in m["results"])
            if not (self.vision and pics and e.status in (400, 404, 415, 422, 500)):
                raise
            self.vision = False               # perhaps it cannot see: once more without pictures
            try:
                got = self.call("POST", "/chat/completions", self._body(system, tools, history))
            except HttpProblem:
                self.vision = True
                raise e from None
        try:
            choice = got["choices"][0]
            msg = choice["message"]
        except (KeyError, IndexError, TypeError):
            raise Problem(f"{self.name} gave an answer without a message.") from None
        raw = {k: v for k, v in msg.items() if v is not None and k not in (
            "reasoning", "reasoning_content", "refusal", "annotations", "audio", "function_call")}
        raw["role"] = "assistant"
        raw.setdefault("content", "")
        calls = []
        for i, c in enumerate(msg.get("tool_calls") or []):
            f = c.get("function") or {}
            args = _args(f.get("arguments"))
            if args is None:
                f["arguments"] = "{}"            # some servers cannot take broken JSON back
            c["id"] = c.get("id") or f"call_{len(history)}_{i}"
            calls.append(Call(c["id"], f.get("name") or "", args))
        if not calls:
            raw.pop("tool_calls", None)
        why = choice.get("finish_reason")
        stop = {"length": "length", "content_filter": "refusal"}.get(why) or ("calls" if calls else "done")
        if msg.get("refusal"):
            stop = "refusal"
        text = msg.get("content") or ""
        if isinstance(text, list):               # content parts
            text = "".join(p.get("text", "") for p in text if isinstance(p, dict) and p.get("type") == "text")
        return Reply(unthink(text), calls, stop, raw, 0.0 if self.service == "local" else None)

    def models(self):
        got = self.call("GET", "/models", timeout=8)
        return [m for m in got.get("data", []) if isinstance(m, dict) and m.get("id")]


def unthink(text):
    """The answer without the reasoning that some local models write into it."""
    text = re.sub(r"<think>.*?</think>", "", text, flags=re.S)
    return text.split("</think>")[-1].strip()


class Responses(Http):
    """OpenAI's own API: its newer models use tools only here. Nothing is stored there for the conversation."""
    effort = "medium"

    def _input(self, history):
        out = []
        for m in history:
            if m["role"] == "user":
                out.append({"role": "user", "content": m["text"]})
            elif m["role"] == "assistant":
                if m.get("by") == self.by and m.get("raw") is not None:
                    out += m["raw"]
                    continue
                if m["text"]:
                    out.append({"role": "assistant", "content": m["text"]})
                out += [{"type": "function_call", "call_id": c.id, "name": c.name,
                         "arguments": json.dumps(c.input or {}, ensure_ascii=False)} for c in m["calls"]]
            else:
                for r in m["results"]:
                    out.append({"type": "function_call_output", "call_id": r["id"], "output": _said(r) if not r.get("png")
                                else [{"type": "input_text", "text": _said(r)},
                                      {"type": "input_image", "image_url": _data_url(r["png"])}]})
        return out

    def ask(self, system, tools, history):
        got = self.call("POST", "/responses", {
            "model": self.model, "instructions": system, "input": self._input(history), "store": False,
            "include": ["reasoning.encrypted_content"], "reasoning": {"effort": self.effort},
            "max_output_tokens": MAX_TOKENS,
            "tools": [{"type": "function", "name": t["name"], "description": t["description"],
                       "parameters": t["input_schema"], "strict": False} for t in tools]})
        text, calls, refused = [], [], False
        items = got.get("output") or []
        for it in items:
            if it.get("type") == "message":
                for p in it.get("content") or []:
                    refused |= p.get("type") == "refusal"
                    if p.get("type") == "output_text":
                        text.append(p.get("text", ""))
            elif it.get("type") == "function_call":
                calls.append(Call(it.get("call_id"), it.get("name") or "", _args(it.get("arguments"))))
        why = (got.get("incomplete_details") or {}).get("reason")
        if got.get("status") == "failed":
            raise Problem(f"OpenAI could not answer ({(got.get('error') or {}).get('message', 'no reason given')}).")
        stop = "refusal" if refused or why == "content_filter" else "length" if why == "max_output_tokens" else \
            why or ("calls" if calls else "done")
        return Reply("\n".join(text).strip(), calls, stop, items)

    def models(self):
        return Chat.models(self)


class Ollama(Http):
    """Ollama's own API: only here can the length of the memory be set."""
    vision, context = False, LOCAL_CONTEXT

    def look(self):
        """What the model can do and how long its memory may be."""
        got = self.call("POST", "/api/show", {"model": self.model}, timeout=10)
        self.can = got.get("capabilities") or []
        self.vision = "vision" in self.can
        longest = [v for k, v in (got.get("model_info") or {}).items()
                   if k.endswith(".context_length") and isinstance(v, int)]
        self.context = min([LOCAL_CONTEXT, *longest])
        return self

    def ask(self, system, tools, history):
        if not hasattr(self, "can"):
            self.look()
        if "tools" not in self.can:
            raise Problem(f"The model {self.model} cannot build scenes: it does not know how to use tools. Choose "
                          f"another one.")
        limit = min(LOCAL_MAX_TOKENS, self.context // 4)
        history = fit(history, self.context, limit + (len(system) + len(json.dumps(tools))) / CHARS_PER_TOKEN)
        out = [{"role": "system", "content": system}]
        for m in history:
            if m["role"] == "user":
                out.append({"role": "user", "content": m["text"]})
            elif m["role"] == "assistant":
                calls = [{"function": {"name": c.name, "arguments": c.input or {}}} for c in m["calls"]]
                out.append({"role": "assistant", "content": m["text"], **({"tool_calls": calls} if calls else {})})
            else:
                out += [{"role": "tool", "tool_name": r["name"], "content": _said(r)} for r in m["results"]]
                pics = [base64.standard_b64encode(r["png"]).decode("ascii") for r in m["results"] if r.get("png")]
                if pics and self.vision:
                    out.append({"role": "user", "content": "(The picture you asked for.)", "images": pics})
        got = self.call("POST", "/api/chat", {
            "model": self.model, "messages": out, "stream": False, "keep_alive": "15m",
            "options": {"num_ctx": self.context, "num_predict": limit},
            "tools": [{"type": "function", "function": {"name": t["name"], "description": t["description"],
                                                        "parameters": t["input_schema"]}} for t in tools]})
        msg = got.get("message") or {}
        calls = [Call(f"call_{len(history)}_{i}", (c.get("function") or {}).get("name") or "",
                      _args((c.get("function") or {}).get("arguments")))
                 for i, c in enumerate(msg.get("tool_calls") or [])]
        stop = "length" if got.get("done_reason") == "length" else "calls" if calls else "done"
        return Reply(unthink(msg.get("content") or ""), calls, stop, None, 0.0)

    def models(self):
        """Its models that can use tools (the others cannot build a scene)."""
        out = []
        for m in self.call("GET", "/api/tags", timeout=4).get("models", []):
            try:
                one = Ollama(self.service, m["name"], self.base, session=self.session).look()
            except Problem:
                continue
            if "tools" in one.can:
                out.append({"id": m["name"], "vision": one.vision, "remote": bool(m.get("remote_host"))})
        return out


class Claude:
    """Anthropic's API with its own package. `client` is an anthropic.Anthropic (or a stand-in in the tests)."""
    service, vision = "claude", True

    def __init__(self, client, model="claude-opus-5-6", effort="medium"):
        self.client, self.model, self.effort = client, model, effort

    by = Http.by
    name = Http.name

    def _messages(self, history):
        out = []
        for m in history:
            if m["role"] == "user":
                out.append({"role": "user", "content": m["text"]})
            elif m["role"] == "assistant":
                if m.get("by") == self.by and m.get("raw") is not None:
                    out.append({"role": "assistant", "content": m["raw"]})
                    continue
                out.append({"role": "assistant", "content":
                            ([{"type": "text", "text": m["text"]}] if m["text"] else []) +
                            [{"type": "tool_use", "id": re.sub(r"[^A-Za-z0-9_-]", "_", c.id), "name": c.name,
                              "input": c.input or {}} for c in m["calls"]]})
            else:
                out.append({"role": "user", "content": [
                    {"type": "tool_result", "tool_use_id": re.sub(r"[^A-Za-z0-9_-]", "_", r["id"]),
                     "content": r["text"] if not r.get("png") else [
                         {"type": "image", "source": {"type": "base64", "media_type": "image/png",
                                                      "data": base64.standard_b64encode(r["png"]).decode("ascii")}},
                         {"type": "text", "text": r["text"]}],
                     **({"is_error": True} if r["error"] else {})} for r in m["results"]]})
        return out

    def ask(self, system, tools, history):
        """The refusal fallback lets another Claude model answer when a safety filter stops this one."""
        try:
            msg = self.client.beta.messages.create(
                model=self.model, max_tokens=MAX_TOKENS, system=system, tools=tools, messages=self._messages(history),
                output_config={"effort": self.effort}, cache_control={"type": "ephemeral"},
                betas=["server-side-fallback-2026-07-01"], fallbacks="default")
        except Exception as e:  # noqa: BLE001
            raise Problem(explain_claude(e)) from e
        u, p, cost = getattr(msg, "usage", None), CLAUDE_PRICES.get(self.model), None
        if u is not None and p:
            n = [getattr(u, k, 0) or 0 for k in ("input_tokens", "cache_creation_input_tokens",
                                                 "cache_read_input_tokens", "output_tokens")]
            cost = sum(a * b for a, b in zip(n, p)) / 1e6
        calls = [Call(b.id, b.name, b.input) for b in msg.content if b.type == "tool_use"]
        stop = {"end_turn": "done", "tool_use": "calls", "max_tokens": "length"}.get(msg.stop_reason, msg.stop_reason)
        return Reply("\n".join(b.text for b in msg.content if b.type == "text" and b.text.strip()), calls, stop,
                     msg.content, cost)

    def models(self):
        return [{"id": m.id} for m in self.client.models.list(limit=50).data]


def explain_claude(e):
    """An error of the anthropic package in plain words."""
    try:
        import anthropic as a
    except ImportError:
        a = None
    for kind, text in () if a is None else (
            (a.AuthenticationError, "Claude did not accept the key. Check anthropic_api_key."),
            (a.PermissionDeniedError, "This key may not use the model."),
            (a.RateLimitError, "Too many requests at the moment. Wait a minute and send it again."),
            (a.BadRequestError, f"Claude did not accept the request: {getattr(e, 'message', e)}"),
            (a.APITimeoutError, "Claude took too long. Send it again."),
            (a.APIConnectionError, "Claude cannot be reached. Is there an internet connection?"),
            (a.APIStatusError, "Claude has a problem. Try again later.")):
        if isinstance(e, kind):
            return text
    return f"Something went wrong ({type(e).__name__}: {e})."


SERVICES = {      # in the order in which one is taken when the person chose none: a key was set on purpose
    "claude": {"name": "Claude", "kind": Claude, "key": "anthropic_api_key", "model": "claude-opus-5-6",
               "to": "Anthropic"},
    "openai": {"name": "OpenAI", "kind": Responses, "key": "openai_api_key", "model": "gpt-6.2-sol", "to": "OpenAI",
               "base": "https://api.openai.com/v1"},
    "gemini": {"name": "Gemini", "kind": Chat, "key": "gemini_api_key", "model": "gemini-3.8-flash", "to": "Google",
               "base": "https://generativelanguage.googleapis.com/v1beta/openai"},
    "mistral": {"name": "Mistral", "kind": Chat, "key": "mistral_api_key", "model": "mistral-large-latest",
                "to": "Mistral", "base": "https://api.mistral.ai/v1"},
    "openrouter": {"name": "OpenRouter", "kind": Chat, "key": "openrouter_api_key", "model": "~openai/gpt-sol-latest",
                   "to": "OpenRouter and the company behind the model", "base": "https://openrouter.ai/api/v1"},
    "local": {"name": "The model server", "kind": Chat, "config": "assistant_server"},
    "ollama": {"name": "Ollama", "kind": Ollama, "config": "assistant_ollama"},
}
USUAL = {"local": ("http://127.0.0.1:1234/v1", "http://127.0.0.1:8000/v1", "http://127.0.0.1:8080/v1"),
         "ollama": ("http://127.0.0.1:11434",)}        # LM Studio, vLLM and llama.cpp; Ollama
HOME = {"127.0.0.1", "localhost", "::1"}


HINTS = {
    "claude": "You pay Anthropic for what you use.",
    "openai": "You pay OpenAI for what you use.",
    "gemini": "Google has a free tier; what you send on it may be used to improve Google's products.",
    "mistral": "You pay Mistral for what you use.",
    "openrouter": "Models of many companies with one key.",
    "ollama": "Free and without a key. Install it from ollama.com, then in a terminal: ollama pull qwen3.8:27b (19 GB, "
              "for a graphics card with 24 GB; a smaller model that can use tools works too, with more mistakes).",
    "local": "Your own server with the OpenAI chat API: LM Studio, vLLM or llama.cpp, with tool calling switched on. "
             "Leave the address empty for the usual ports of this computer."}
KEY = re.compile(r"[\x21-\x7e]{8,500}")
TRIAL = [{"name": "report_colour", "description": "Reports a colour.", "input_schema": {
    "type": "object", "properties": {"colour": {"type": "string"}}, "required": ["colour"]}}]


def _addresses(service, address=None):
    given = address or str(get_config(SERVICES[service]["config"], "") or "").strip()
    if not given:
        return USUAL[service]
    u = urlparse(given)
    if u.scheme not in ("http", "https") or not u.hostname:
        s = SERVICES[service]
        raise Problem(f"The address of {s['name']} ({s['config']} in config) must look like {USUAL[service][-1]}")
    return (given,)


def _server_key(service, address=None):
    """The kept key of the lab's server, for the address it was given for only: never for another one, nor for whatever
    happens to listen on a usual port."""
    kept = str(get_config("assistant_server", "") or "").strip()
    if service != "local" or not kept or (address and address.rstrip("/") != kept.rstrip("/")):
        return None
    return get_secret("assistant_server_api_key")[0]


def _open(base):
    """Whether something listens at an address. In WSL a closed port does not refuse but stays silent, so not for long."""
    u = urlparse(base)
    try:
        port = u.port or (443 if u.scheme == "https" else 80)
        with socket.create_connection((u.hostname, port), timeout=1 if u.hostname in HOME else 4):
            return True
    except (OSError, ValueError):
        return False


def _reach(service, address=None, key=None):
    """(address, its models [{id, ...}]) of a model server that answers, or (None, [])."""
    key = key or _server_key(service, address)
    bases = _addresses(service, address)
    with ThreadPoolExecutor(len(bases)) as pool:
        there = list(pool.map(_open, bases))
    for base in [b for b, answers in zip(bases, there) if answers]:
        try:
            return base, SERVICES[service]["kind"](service, "", base, key).models()
        except (Problem, AttributeError, KeyError, TypeError):
            continue
    return None, []


def _claude(key, model, effort):
    try:
        import anthropic
    except ImportError:
        raise Problem('The package for Claude is missing. In a terminal: uv pip install "anthropic>=2.25"') from None
    return Claude(anthropic.Anthropic(api_key=key), model, effort)


def connect(choice, effort="medium", key=None, address=None):
    """The model behind service[:model]. Problem when it cannot be used, with what to do. key and address: instead of
    the kept ones (attach)."""
    choice = str(choice).strip()
    service, _, model = choice.partition(":")
    if service not in SERVICES:
        if choice.startswith("claude-"):
            service, model = "claude", choice
        else:
            raise Problem(f"{choice!r}: write the model as service:model, with the service one of "
                          f"{', '.join(SERVICES)}")
    s = SERVICES[service]
    if s.get("key"):
        key = key or get_secret(s["key"])[0]
        if not key:
            raise Problem(f"There is no key for {s['name']} yet. Give it under Models on the page, or in a terminal: "
                          f"python -m coupledcarla.settings --set {s['key']}")
        if service == "claude":
            return _claude(key, model or s["model"], effort)
        m = s["kind"](service, model or s["model"], s["base"], key)
        m.effort = effort
        return m
    base, there = _reach(service, address, key)
    if base is None:
        raise Problem(f"{s['name']} does not answer at {' or '.join(_addresses(service, address))}")
    there = [m for m in there if not NOT_CHAT.search(m["id"])] or there
    found = next((m for m in there if m["id"] == model), None) if model else (there or [None])[0]
    if found is None:
        raise Problem(f"{s['name']} has no {model or 'model that can use tools'}" +
                      (f"; it has {', '.join(m['id'] for m in there[:8])}" if there else
                       ". Get one in a terminal, for example: ollama pull qwen3.8:27b" if service == "ollama" else ""))
    m = s["kind"](service, found["id"], base, (key or _server_key(service, address)) if service == "local" else None)
    if service == "ollama":
        m.look()
        m.remote = found.get("remote", False)
    else:
        n = found.get("max_model_len")           # vLLM says it
        m.context = n if isinstance(n, int) and n > 0 else LOCAL_CONTEXT
    return m


def trial(model):
    """Seconds that a small question took. Problem when the model does not answer it with a tool: then it cannot build
    a scene either."""
    t = time.monotonic()
    got = model.ask("Use the tool when you are asked to.", TRIAL,
                    [{"role": "user", "text": "Report the colour blue with the tool."}])
    if not any(c.name == "report_colour" and c.input for c in got.calls):
        raise Problem(f"{model.model} answers, but it did not use the tool it was asked to use, so it cannot build "
                      "scenes. Choose another model" +
                      (", or switch tool calling on in the server." if model.service == "local" else "."))
    return time.monotonic() - t


def attach(service, key="", address="", model="", effort="medium"):
    """(model, seconds of its trial): connects a service with a new key or address, tries it, and only then keeps the
    key in `secret`, and the address and the choice in `config`."""
    if service not in SERVICES:
        raise Problem(f"The service is one of {', '.join(SERVICES)}.")
    s, key, address = SERVICES[service], str(key or "").strip(), str(address or "").strip()
    entry = s.get("key") or ("assistant_server_api_key" if service == "local" else None)
    if key and not KEY.fullmatch(key):
        raise Problem("This does not look like a key: a key is one piece of plain letters, digits and signs.")
    if key and entry and get_secret(entry)[1] == "env":
        raise Problem(f"This key comes from the environment variable {ENV[entry]}, which goes before a kept one. "
                      "Change it there.")
    if not s.get("key"):
        if address and "://" not in address:
            address = "http://" + address
        if service == "local" and address and not urlparse(address).path.strip("/"):
            address = address.rstrip("/") + "/v1"
        if key and not address:
            address = str(get_config(s["config"], "") or "").strip()
            if not address:
                raise Problem("Give the address of the server too: its key is sent there and nowhere else.")
    try:
        m = connect(f"{service}:{model}" if model else service, effort, key or None, address or None)
        took = trial(m)
    except Problem as e:
        raise Problem(str(e).replace(key, "(the key)") if key else str(e)) from None
    if not s.get("key") and address:
        if service == "local" and not key and not _server_key(service, address):
            drop_secret("assistant_server_api_key")         # it was another server's
        set_config(s["config"], address)
    if key and entry:
        merge_secrets({entry: key})
    set_config("assistant_model", m.by)
    return m, took


def forget(service):
    """Takes the kept key or address of a service out of `secret` and `config`."""
    s = SERVICES.get(service)
    if s is None:
        raise Problem(f"The service is one of {', '.join(SERVICES)}.")
    entry = s.get("key") or "assistant_server_api_key"
    if s.get("key") and get_secret(entry)[1] == "env":
        raise Problem(f"This key comes from the environment variable {ENV[entry]}. Remove it there.")
    if s.get("key") or service == "local":
        drop_secret(entry)
    if s.get("config"):
        set_config(s["config"], "")
    if str(get_config("assistant_model", "") or "").partition(":")[0] == service:
        set_config("assistant_model", "")


def services():
    """Every service and how it stands, for the page's Models window. Never a key, only whether there is one."""
    def look(service):
        s = SERVICES[service]
        one = {"id": service, "name": "Your own model server" if service == "local" else s["name"],
               "hint": HINTS[service], "needs": "key" if s.get("key") else "address"}
        if s.get("key"):
            key, where = get_secret(s["key"])
            one.update(ready=bool(key), kept=bool(key) and where != "env", get_key=HOW[s["key"]],
                       state=("Key from the environment" if where == "env" else "Key kept") if key else "No key yet")
        else:
            one.update(address=str(get_config(s["config"], "") or ""), usual=USUAL[service][0])
            try:
                base, there = _reach(service)
                n = len([m for m in there if not NOT_CHAT.search(m["id"])])
                one.update(ready=bool(n), state="Not running" if base is None else
                           "Running, but without a model that can use tools" if not n else
                           f"Running, {n} model{'' if n == 1 else 's'}")
            except Problem as e:
                one.update(ready=False, state=str(e))
            one["kept"] = bool(one["address"])
        return one
    names = ("ollama", "local", "claude", "gemini", "openai", "mistral", "openrouter")
    with ThreadPoolExecutor(len(names)) as pool:
        return list(pool.map(look, names))


def goes_to(model):
    """Who gets what the person types: a name, or None when it stays on this computer."""
    s = SERVICES[model.service]
    if s.get("to"):
        return s["to"]
    if getattr(model, "remote", False):
        return "Ollama's cloud"
    host = urlparse(model.base).hostname
    return None if host in HOME else host


def available():
    """What can be used now: [{id, label, local}], local models first, then the services with a key."""
    out = []
    for service in ("ollama", "local"):
        try:
            base, models = _reach(service)
        except Problem:
            continue
        for m in models if base else ():
            if not NOT_CHAT.search(m["id"]):
                near = urlparse(base).hostname in HOME and not m.get("remote")
                where = "on this computer" if near else "Ollama cloud" if m.get("remote") else urlparse(base).hostname
                out.append({"id": f"{service}:{m['id']}", "local": near,
                            "label": f"{m['id'].rsplit('/', 1)[-1]} ({where})"})
    for service, s in SERVICES.items():
        if not s.get("key") or not get_secret(s["key"])[0]:
            continue
        ids = [s["model"]]
        try:
            more = [m["id"].removeprefix("models/") for m in connect(service).models()]
            if service != "openrouter":              # hundreds: written as openrouter:NAME with --model or in config
                ids += sorted(i for i in more if i not in ids and not NOT_CHAT.search(i))
        except Exception:  # noqa: BLE001 - the list is a help; the usual model stays in it
            pass
        out += [{"id": f"{service}:{i}", "label": f"{i.split('/')[-1]} ({s['name']})", "local": False} for i in ids]
    return out


def choose(wanted=None, effort="medium"):
    """(model, None), or (None, what to do): the wanted one, else config's assistant_model, else the first there is."""
    wanted = wanted or str(get_config("assistant_model", "") or "").strip()
    if wanted:
        try:
            return connect(wanted, effort), None
        except Problem as e:
            return None, str(e)
    for service, s in SERVICES.items():
        if s.get("key") and not get_secret(s["key"])[0]:
            continue
        try:
            return connect(service, effort), None
        except Problem:
            continue
    return None, (NONE + " Without a key: start Ollama (ollama.com) and get a model that can use "
                  "tools and see pictures, for example: ollama pull qwen3.8:27b on a GPU with 24 GB. With a key: python "
                  "-m coupledcarla.assistant --connect followed by " +
                  ", ".join(k for k, s in SERVICES.items() if s.get("key")))
