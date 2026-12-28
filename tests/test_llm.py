"""llm.py: one conversation, given to every kind of language model in its own form, against stand-in servers on this
computer. No network, no key, no anthropic package."""
import base64
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from coupledcarla import assistant as asst
from coupledcarla import llm, settings

PNG = b"\x89PNG-not-really"
TOOLS = [{"name": "look", "description": "Look.", "input_schema": {"type": "object", "properties": {}}}]
HISTORY = [{"role": "user", "text": "hi"},
           {"role": "assistant", "text": "", "calls": [llm.Call("c1", "look", {}), llm.Call("c2", "look", None)],
            "by": "claude:x", "raw": ["not for others"]},
           {"role": "tools", "results": [{"id": "c1", "name": "look", "text": "seen", "png": PNG, "error": False},
                                         {"id": "c2", "name": "look", "text": "bad", "png": None, "error": True}]}]
DATA = base64.b64encode(PNG).decode()


@pytest.fixture
def server():
    """(address, replies {path: [(status, body), ...] or a body}, requests [(path, headers, body)])."""
    replies, seen = {}, []

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            seen.append((self.path, dict(self.headers), json.loads(self.rfile.read(n) or b"null")))
            got = replies.get(self.path, (404, {"error": {"message": "nothing here"}}))
            if isinstance(got, list):
                got = got.pop(0)
            code, body = got if isinstance(got, tuple) else (200, got)
            data = json.dumps(body).encode()
            self.send_response(code)
            if code in (301, 302):
                self.send_header("Location", "http://127.0.0.1:1/")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        do_GET = do_POST
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), H)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    yield f"http://127.0.0.1:{httpd.server_address[1]}", replies, seen
    httpd.shutdown()
    httpd.server_close()


@pytest.fixture
def keys(monkeypatch):
    """This project's keys and config, as the test sets them."""
    have, conf = {}, {}
    monkeypatch.setattr(llm, "get_secret", lambda name: (have.get(name), "secret"))
    monkeypatch.setattr(llm, "get_config", lambda name, default=None: conf.get(name, default))
    monkeypatch.setattr(llm, "USUAL", {"local": ("http://127.0.0.1:9/v1",), "ollama": ("http://127.0.0.1:9",)})
    return have, conf


def chat(content=None, why="stop", **more):
    return {"choices": [{"finish_reason": why, "message": {"role": "assistant", "content": content, **more}}]}


def test_chat_completions(server):
    url, replies, seen = server
    sig = {"google": {"thought_signature": "S"}}
    replies["/chat/completions"] = [
        chat(why="tool_calls", reasoning_content="hm", tool_calls=[
            {"id": "z", "type": "function", "function": {"name": "look", "arguments": '{"a": 1}'},
             "extra_content": sig}, {"type": "function", "function": {"name": "look", "arguments": "{broken"}}]),
        chat("<think>secret</think> Done."), chat("x", "length"), chat("x", "content_filter")]
    m = llm.Chat("gemini", "g", url, "KEY")
    got = m.ask("SYS", TOOLS, HISTORY)
    path, head, body = seen[0]
    assert head["Authorization"] == "Bearer KEY" and [x["role"] for x in body["messages"]] == [
        "system", "user", "assistant", "tool", "tool", "user"]
    assert [c["id"] for c in body["messages"][2]["tool_calls"]] == ["c1", "c2"] and "raw" not in json.dumps(body)
    assert body["messages"][4]["content"] == "Error: bad"
    assert body["messages"][5]["content"][1]["image_url"]["url"].endswith(DATA)
    assert got.stop == "calls" and got.calls[0].input == {"a": 1} and got.calls[1].input is None and got.cost is None
    # its own reply goes back as it was (the signature too), without the reasoning and the broken JSON
    more = HISTORY + [{"role": "assistant", "text": "", "calls": got.calls, "by": m.by, "raw": got.raw}]
    got = m.ask("SYS", TOOLS, more)
    back = seen[1][2]["messages"][-1]
    assert back["tool_calls"][0]["extra_content"] == sig and "reasoning_content" not in back
    assert back["tool_calls"][1]["function"]["arguments"] == "{}" and back["tool_calls"][1]["id"] == got_id(more)
    assert got.text == "Done." and got.stop == "done"
    assert m.ask("SYS", TOOLS, HISTORY).stop == "length" and m.ask("SYS", TOOLS, HISTORY).stop == "refusal"


def got_id(history):
    return history[-1]["calls"][1].id


def test_a_server_that_cannot_see_gets_no_pictures(server):
    url, replies, seen = server
    replies["/chat/completions"] = [(400, {"error": {"message": "no images"}}), chat("ok")]
    m = llm.Chat("local", "m", url)
    assert m.ask("SYS", TOOLS, HISTORY).text == "ok" and m.vision is False
    assert DATA in json.dumps(seen[0][2]) and DATA not in json.dumps(seen[1][2])
    replies["/chat/completions"] = [(400, {"error": {"message": "other reason"}})] * 2
    m = llm.Chat("local", "m", url)
    with pytest.raises(llm.Problem, match="other reason"):
        m.ask("SYS", TOOLS, HISTORY)
    assert m.vision is True


def test_openai_responses(server):
    url, replies, seen = server
    items = [{"type": "reasoning", "id": "r", "encrypted_content": "E", "summary": []},
             {"type": "function_call", "id": "f", "call_id": "q", "name": "look", "arguments": "{}"}]
    replies["/responses"] = [
        {"status": "completed", "output": items},
        {"status": "completed", "output": [{"type": "message", "content": [{"type": "output_text", "text": "Hi"}]}]},
        {"status": "completed", "output": [{"type": "message", "content": [{"type": "refusal", "refusal": "no"}]}]},
        {"status": "incomplete", "incomplete_details": {"reason": "max_output_tokens"}, "output": items}]
    m = llm.Responses("openai", "gpt", url, "KEY")
    got = m.ask("SYS", TOOLS, HISTORY)
    body = seen[0][2]
    assert body["store"] is False and body["instructions"] == "SYS" and body["tools"][0]["strict"] is False
    assert [i.get("type", "message") for i in body["input"]] == ["message", "function_call", "function_call",
                                                                "function_call_output", "function_call_output"]
    assert body["input"][3]["output"][1]["image_url"].endswith(DATA) and got.calls[0].id == "q"
    got = m.ask("SYS", TOOLS, HISTORY + [{"role": "assistant", "text": "", "calls": got.calls, "by": m.by,
                                          "raw": got.raw}])
    assert seen[1][2]["input"][-2:] == items and got.text == "Hi" and got.stop == "done"
    assert m.ask("SYS", TOOLS, HISTORY).stop == "refusal" and m.ask("SYS", TOOLS, HISTORY).stop == "length"


def ollama(replies, *names, **show):
    replies["/api/tags"] = {"models": [{"name": n} for n in names]}
    replies["/api/show"] = {"capabilities": ["completion", "tools", "vision"],
                            "model_info": {"x.context_length": 131072}, **show}


def test_ollama(server, keys):
    url, replies, seen = server
    have, conf = keys
    conf["assistant_ollama"] = url
    ollama(replies, "seer:9b")
    replies["/api/chat"] = [{"message": {"content": "", "tool_calls": [{"function": {"name": "look", "arguments": {}}}]},
                             "done_reason": "stop"}, {"message": {"content": "cut"}, "done_reason": "length"}]
    m, missing = llm.choose()
    assert missing is None and m.by == "ollama:seer:9b" and m.vision and llm.goes_to(m) is None
    got = m.ask("SYS", TOOLS, HISTORY)
    body = seen[-1][2]
    assert body["options"]["num_ctx"] == llm.LOCAL_CONTEXT and body["stream"] is False
    assert body["messages"][2]["tool_calls"][0]["function"]["arguments"] == {}
    assert body["messages"][3] == {"role": "tool", "tool_name": "look", "content": "seen"}
    assert body["messages"][-1]["images"] == [DATA] and got.stop == "calls" and got.cost == 0
    assert m.ask("SYS", TOOLS, HISTORY).stop == "length"
    assert llm.available() == [{"id": "ollama:seer:9b", "local": True, "label": "seer:9b (on this computer)"}]
    with pytest.raises(llm.Problem, match="has no ghost; it has seer:9b"):
        llm.connect("ollama:ghost")
    ollama(replies, "old:7b", capabilities=["completion"])
    with pytest.raises(llm.Problem, match="no model that can use tools"):
        llm.connect("ollama")


def test_a_model_server_of_the_lab(server, keys):
    url, replies, seen = server
    have, conf = keys
    have["assistant_server_api_key"] = "LAB"
    conf["assistant_server"] = url
    replies["/models"] = {"data": [{"id": "text-embed"}, {"id": "org/big", "max_model_len": 16000}]}
    m = llm.connect("local")
    assert m.model == "org/big" and m.context == 16000 and seen[-1][1]["Authorization"] == "Bearer LAB"
    m.base = "http://gpu.lab:8000/v1"
    assert llm.goes_to(m) == "gpu.lab"
    conf["assistant_server"] = "gpu.lab:8000"
    with pytest.raises(llm.Problem, match="must look like"):
        llm.connect("local")


def test_a_key_goes_only_to_its_own_service(server, keys, monkeypatch):
    url, replies, seen = server
    have, _ = keys
    have.update(openai_api_key="SECRET", assistant_server_api_key="LAB")
    monkeypatch.setitem(llm.USUAL, "local", (url,))              # something on a usual port, not set in config
    replies["/models"] = {"data": [{"id": "m"}]}
    llm.connect("local")
    assert "Authorization" not in seen[-1][1]
    monkeypatch.setitem(llm.SERVICES, "openai", dict(llm.SERVICES["openai"], base=url))
    replies["/responses"] = (302, {})
    m, _ = llm.choose()                                          # a key was set on purpose: before the local one
    assert m.by == "openai:gpt-6.2-sol" and llm.goes_to(m) == "OpenAI"
    with pytest.raises(llm.Problem) as e:                        # a redirect is not followed
        m.ask("SYS", TOOLS, HISTORY)
    assert "SECRET" not in str(e.value) and seen[-1][1]["Authorization"] == "Bearer SECRET"
    replies["/responses"] = (401, {"error": {"message": "Incorrect key SECRET"}})
    with pytest.raises(llm.Problem, match="did not accept the key") as e:
        m.ask("SYS", TOOLS, HISTORY)
    assert "SECRET" not in str(e.value)
    replies["/models"] = {"data": [{"id": "gpt-new"}, {"id": "text-embedding-9"}, {"id": "gpt-6.2-sol"}]}
    assert [o["id"] for o in llm.available()] == ["local:gpt-new", "local:gpt-6.2-sol", "openai:gpt-6.2-sol",
                                                  "openai:gpt-new"]


def test_wrong_choices_say_what_to_do(keys):
    for choice, words in (("openai", "--set openai_api_key"), ("claude", "--set anthropic_api_key"),
                          ("claude-opus-5-6", "--set anthropic_api_key"), ("skynet:1", "service:model"),
                          ("local", "does not answer at"), ("ollama:x", "does not answer at")):
        model, missing = llm.choose(choice)
        assert model is None and words in missing


def test_a_small_memory_keeps_the_newest():
    old = [{"role": "tools", "results": [{"id": str(i), "name": "look", "text": "x" * 6000, "png": PNG,
                                          "error": False}]} for i in range(6)]
    got = llm.fit([{"role": "user", "text": "q"}] + old, 12000, 4000)
    res = [m["results"][0] for m in got[1:]]
    assert [bool(r["png"]) for r in res] == [False] * 5 + [True] and res[-1]["text"] == "x" * 6000
    assert "shortened" in res[0]["text"] and old[0]["results"][0]["png"] is PNG            # the original is untouched
    with pytest.raises(llm.Problem, match="too long for this model"):
        llm.fit([{"role": "user", "text": "x" * 90000}], 12000, 4000)


def test_the_instructions_fit_a_local_model():
    n = (len(asst.PROMPT) + len(json.dumps(asst.TOOLS))) / llm.CHARS_PER_TOKEN
    assert n + llm.LOCAL_MAX_TOKENS < llm.LOCAL_CONTEXT * 0.5            # half is left for the conversation


def test_changing_the_model_halfway(server, tmp_path):
    url, replies, seen = server
    replies["/chat/completions"] = [chat(why="tool_calls", tool_calls=[
        {"id": "z", "function": {"name": "get_scene", "arguments": "{}"}}]), chat("One")]
    replies["/responses"] = {"status": "completed", "output": [
        {"type": "message", "content": [{"type": "output_text", "text": "Two"}]}]}
    a = asst.Assistant(llm.Chat("local", "m", url), tmp_path)
    a.say("first")
    assert a.use(llm.Responses("openai", "gpt", url)) and a.say("second")
    assert [c["text"] for c in a.chat] == ["first", "One", "second", "Two"]
    assert [i.get("type", i.get("role")) for i in seen[-1][2]["input"]] == [
        "user", "function_call", "function_call_output", "assistant", "user"]
    assert a.view()["model"] == "openai:gpt" and a.view()["cost_known"] is False


@pytest.fixture
def files(tmp_path, monkeypatch):
    """The project's real `secret` and `config`, in a folder of the test, without this computer's environment."""
    monkeypatch.setattr(settings, "ROOT", tmp_path)
    for name in settings.ENV.values():
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setattr(llm, "USUAL", {"local": ("http://127.0.0.1:9/v1",), "ollama": ("http://127.0.0.1:9",)})
    return lambda name: json.loads((tmp_path / name).read_text()) if (tmp_path / name).exists() else {}


USED = chat(why="tool_calls", tool_calls=[{"id": "a", "function": {"name": "report_colour",
                                                                   "arguments": '{"colour": "blue"}'}}])


def test_a_key_is_kept_only_when_it_works(server, files, monkeypatch):
    url, replies, seen = server
    monkeypatch.setitem(llm.SERVICES, "gemini", dict(llm.SERVICES["gemini"], base=url))
    replies["/chat/completions"] = (401, {"error": {"message": "bad key AIza-SECRET"}})
    with pytest.raises(llm.Problem, match="did not accept the key") as e:
        llm.attach("gemini", "AIza-SECRET")
    assert "SECRET" not in str(e.value) and files("secret") == {} and files("config") == {}
    replies["/chat/completions"] = (400, [{"error": {"code": 400, "message": "Please pass a valid API key"}}])
    with pytest.raises(llm.Problem, match="did not accept the key"):       # Google's way to say it
        llm.attach("gemini", "AIza-SECRET")
    replies["/chat/completions"] = chat("Blue!")
    with pytest.raises(llm.Problem, match="did not use the tool"):
        llm.attach("gemini", "AIza-SECRET")
    assert files("secret") == {}
    replies["/chat/completions"] = USED
    m, took = llm.attach("gemini", "  AIza-SECRET\n")
    assert m.by == "gemini:gemini-3.8-flash" and took >= 0 and seen[-1][1]["Authorization"] == "Bearer AIza-SECRET"
    assert files("secret")["gemini_api_key"] == "AIza-SECRET" and files("config")["assistant_model"] == m.by
    assert llm.choose()[0].by == m.by                                      # the next start takes it
    one = {s["id"]: s for s in llm.services()}
    assert one["gemini"]["ready"] and not one["claude"]["ready"] and "SECRET" not in json.dumps(one)
    llm.forget("gemini")
    assert not files("secret")["gemini_api_key"] and not files("config")["assistant_model"]
    for wrong in ("two words", "short", "ключ-ключ-ключ"):
        with pytest.raises(llm.Problem, match="does not look like a key"):
            llm.attach("openai", wrong)
    with pytest.raises(llm.Problem, match="service is one of"):
        llm.attach("skynet", "AIza-SECRET")


def test_a_key_of_the_environment_is_left_alone(files, monkeypatch):
    monkeypatch.setenv("COUPLED_CARLA_GEMINI_API_KEY", "from-the-environment")
    for do in (lambda: llm.attach("gemini", "another-key"), lambda: llm.forget("gemini")):
        with pytest.raises(llm.Problem, match="COUPLED_CARLA_GEMINI_API_KEY"):
            do()
    assert next(s for s in llm.services() if s["id"] == "gemini")["kept"] is False and files("secret") == {}


def test_an_address_is_kept_and_a_servers_key_stays_with_it(server, files):
    url, replies, seen = server
    replies["/v1/models"] = {"data": [{"id": "org/big"}]}
    replies["/v1/chat/completions"] = USED
    with pytest.raises(llm.Problem, match="address of the server"):
        llm.attach("local", "LAB-KEY-1")                                   # never to whatever is on a usual port
    llm.attach("local", "LAB-KEY-1", url.removeprefix("http://"))
    assert files("config") == {"assistant_server": url + "/v1", "assistant_model": "local:org/big"}
    assert files("secret")["assistant_server_api_key"] == "LAB-KEY-1"
    assert llm.connect("local").key == "LAB-KEY-1"
    other = url.replace("127.0.0.1", "localhost")                          # another address: not with this key
    m, _ = llm.attach("local", "", other)
    assert m.key is None and "Authorization" not in seen[-1][1]
    assert files("config")["assistant_server"] == other + "/v1" and not files("secret")["assistant_server_api_key"]
    with pytest.raises(llm.Problem, match="does not answer"):
        llm.attach("ollama", "", "127.0.0.1:9")
    assert "assistant_ollama" not in files("config")
    llm.forget("local")
    assert files("config")["assistant_server"] == "" == files("config")["assistant_model"]
