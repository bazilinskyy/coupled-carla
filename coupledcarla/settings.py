"""The machine's own settings and keys, in the project's root as in the user's other projects: `config` (copied from
default.config) and `secret` (copied from default.secret), both JSON and ignored by git; the default.* templates are
committed. Every entry may stay empty; a feature that needs a key says so when it is missing.

    cp default.config config && cp default.secret secret && chmod 600 secret      # then fill in what you use
    python -m coupledcarla.settings                                                 # which keys are set (lengths only)

secret (API keys; never printed, logged, committed or sent anywhere but to their own service):
  google_maps_api_key     Google Photorealistic 3D Tiles (photoreal.py; the CoupledPhotoreal plugin in the CARLA
                          server reads $GOOGLE_MAPS_API_KEY or ~/.config/coupled-carla/google_maps_key on the server
                          machine itself)
  mapillary_token         Mapillary street photos and map features (the street-photo comparison)
  sketchfab_api_token     Sketchfab downloads of openly licensed 3D models (street furniture)
  freesound_api_key       Freesound recordings (engines, horns, rain, city ambience)
  opentopography_api_key  OpenTopography elevation (Copernicus 30 m, national lidar) outside the countries we cover
  tomtom_api_key          TomTom traffic speeds where no open counts exist
  anthropic_api_key       the scene assistant (assistant.py), and Claude (vision) critiques of street-photo spots
                          (realism_check.py critique); optional
  openai_api_key, gemini_api_key, mistral_api_key, openrouter_api_key
                          other language models for the scene assistant (llm.py); optional, as is every key: it also
                          works with a model on this computer
  assistant_server_api_key  the key of config's assistant_server, when that model server wants one
A key is looked up in its environment variable first (GOOGLE_MAPS_API_KEY, MAPILLARY_TOKEN, ...), then in `secret`,
then in the older per-user file ~/.config/coupled-carla/<name> where there was one.

config (this machine):
  mute_sound   true: nothing is played on the speakers (as COUPLED_CARLA_MUTE=1); recordings still work
  assistant_model   the scene assistant's language model as service:model, e.g. ollama:qwen3.8:27b (empty: the first
               there is; python -m coupledcarla.assistant --list)
  assistant_ollama  the address of an Ollama elsewhere (empty: http://127.0.0.1:11434)
  assistant_server  another model server with the OpenAI chat API, e.g. http://127.0.0.1:8000/v1 for vLLM
  config_dir   where the Google tiles ledger, credits and the plugin's key live (default ~/.config/coupled-carla)
"""
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ENV = {"google_maps_api_key": "GOOGLE_MAPS_API_KEY", "mapillary_token": "MAPILLARY_TOKEN",
       "sketchfab_api_token": "SKETCHFAB_API_TOKEN", "freesound_api_key": "FREESOUND_API_KEY",
       "opentopography_api_key": "OPENTOPOGRAPHY_API_KEY", "tomtom_api_key": "TOMTOM_API_KEY",
       "anthropic_api_key": "COUPLED_CARLA_ANTHROPIC_API_KEY",   # not ANTHROPIC_API_KEY: never an ambient key
       "openai_api_key": "COUPLED_CARLA_OPENAI_API_KEY", "gemini_api_key": "COUPLED_CARLA_GEMINI_API_KEY",
       "mistral_api_key": "COUPLED_CARLA_MISTRAL_API_KEY", "openrouter_api_key": "COUPLED_CARLA_OPENROUTER_API_KEY",
       "assistant_server_api_key": "COUPLED_CARLA_ASSISTANT_SERVER_API_KEY"}
LEGACY = {"google_maps_api_key": "google_maps_key", "mapillary_token": "mapillary_token"}
HOW = {"google_maps_api_key": "console.cloud.google.com: a project with billing, the Map Tiles API, an API key",
       "mapillary_token": "mapillary.com/dashboard/developers: register an app, its client token",
       "sketchfab_api_token": "sketchfab.com: Settings, Password & API, API token",
       "freesound_api_key": "freesound.org/apiv2/apply",
       "opentopography_api_key": "portal.opentopography.org: MyOpenTopo, Request API key",
       "tomtom_api_key": "developer.tomtom.com: the dashboard's key",
       "anthropic_api_key": "platform.claude.com: Settings, API keys",
       "openai_api_key": "platform.openai.com: API keys", "gemini_api_key": "aistudio.google.com: Get API key",
       "mistral_api_key": "console.mistral.ai: API keys", "openrouter_api_key": "openrouter.ai: Keys",
       "assistant_server_api_key": "whoever runs the model server (many need none)"}
_MISSING = object()


def _json(path):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except FileNotFoundError:
        return {}
    except ValueError as err:
        raise SystemExit(f"{path} is not valid JSON ({err}); compare it with its default.* template") from None


def _legacy_dir(env):
    if env.get("COUPLED_CARLA_CONFIG_DIR"):
        return Path(env["COUPLED_CARLA_CONFIG_DIR"])
    home = env.get("USERPROFILE") if os.name == "nt" else env.get("HOME")
    return Path(home or Path.home()) / ".config" / "coupled-carla"


def get_secret(name, root=None, env=None):
    """(value, source) of a key: its environment variable, the project's `secret`, or the older per-user file;
    (None, None) when it is set nowhere. Never print the value."""
    env = os.environ if env is None else env
    v = (env.get(ENV.get(name, "")) or "").strip() if name in ENV else ""
    if v:
        return v, "env"
    v = str(_json(Path(root or ROOT) / "secret").get(name) or "").strip()
    if v:
        return v, "secret"
    if name in LEGACY:
        try:
            for line in (_legacy_dir(env) / LEGACY[name]).read_text(encoding="utf-8").splitlines():
                if line.strip() and not line.strip().startswith("#"):
                    return line.strip(), "file"
        except OSError:
            pass
    return None, None


def secret_status(name, root=None, env=None):
    """One line about a key without the key: where it was found and its length, or how to get one."""
    v, src = get_secret(name, root, env)
    if v is None:
        return f"{name}: not set (secret, ${ENV.get(name, '?')}); get one at {HOW.get(name, '?')}"
    where = {"env": f"${ENV[name]}", "secret": "secret", "file": f"~/.config/coupled-carla/{LEGACY.get(name)}"}[src]
    msg = f"{name}: set in {where} ({len(v)} characters)"
    path = Path(root or ROOT) / "secret"
    if src == "secret" and os.name != "nt" and path.stat().st_mode & 0o077:
        msg += f"; {path} is readable by others: chmod 600 it"
    return msg


def get_config(name, default=_MISSING, root=None):
    """An entry of the project's `config`, else of default.config, else `default` (KeyError without one)."""
    root = Path(root or ROOT)
    cfg = {**_json(root / "default.config"), **_json(root / "config")}
    if name in cfg and cfg[name] not in ("", None):
        return cfg[name]
    if default is not _MISSING:
        return default
    if name in cfg:
        return cfg[name]
    raise KeyError(name)


def mute(env=None):
    """Whether sound must stay off the speakers: COUPLED_CARLA_MUTE, else config's mute_sound."""
    env = os.environ if env is None else env
    if env.get("COUPLED_CARLA_MUTE", "") not in ("", "0"):
        return True
    try:
        return bool(get_config("mute_sound", False))
    except SystemExit:
        return False


def set_secrets(names, root=None, ask=None, out=print):
    """Asks for each key in turn without echoing it (getpass) and writes the non-empty answers into the project's
    `secret` (created from default.secret, mode 600). An empty answer keeps what is there. Returns the names set."""
    import getpass
    ask = ask or getpass.getpass
    root = Path(root or ROOT)
    path = root / "secret"
    data = {**_json(root / "default.secret"), **_json(path)}
    done = []
    for name in names:
        if name not in ENV:
            out(f"{name}: not a known key ({', '.join(ENV)})")
            continue
        out(f"{name}: from {HOW[name]}")
        v = (ask(f"  paste {name} (nothing is shown; Enter alone keeps the current one): ") or "").strip()
        if v:
            data[name] = v
            done.append(name)
            out(f"  saved ({len(v)} characters)")
        else:
            out("  unchanged")
    _write_secret(path, data)
    return done


def merge_secrets(entries, root=None):
    """Writes the given {name: value} into the project's `secret` (mode 600), keeping the other entries."""
    root = Path(root or ROOT)
    data = {**_json(root / "default.secret"), **_json(root / "secret")}
    data.update({k: str(v).strip() for k, v in entries.items() if k in ENV and str(v).strip()})
    _write_secret(root / "secret", data)
    return sorted(k for k in entries if k in ENV)


def drop_secret(name, root=None):
    """Takes a key out of the project's `secret`; the other entries stay."""
    path = Path(root or ROOT) / "secret"
    data = _json(path)
    if data.get(name):
        data[name] = ""
        _write_secret(path, data)


def set_config(name, value, root=None):
    """Writes one entry into the project's `config`, keeping the others; the file is made when there is none."""
    path = Path(root or ROOT) / "config"
    data = _json(path)
    if data.get(name) == value:
        return
    data[name] = value
    tmp = path.with_name(".config.tmp")
    tmp.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    os.replace(tmp, path)


def _write_secret(path, data):
    tmp = path.with_name(".secret.tmp")
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
        f.write("\n")
    os.replace(tmp, path)
    if os.name != "nt":
        os.chmod(path, 0o600)


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--set", nargs="*", metavar="NAME", help="type these keys (default: all) without echo into secret")
    ap.add_argument("--merge-stdin", action="store_true", help="merge a JSON object of keys from stdin into secret")
    args = ap.parse_args(argv)
    if args.merge_stdin:
        names = merge_secrets(json.loads(sys.stdin.read() or "{}"))
        print(f"{ROOT / 'secret'}: merged {', '.join(names) or 'nothing'}")
        return 0
    if args.set is not None:
        set_secrets(args.set or list(ENV))
    print(f"{ROOT}: config {'present' if (ROOT / 'config').exists() else 'missing (cp default.config config)'}, "
          f"secret {'present' if (ROOT / 'secret').exists() else 'missing (cp default.secret secret)'}")
    for name in ENV:
        print("  " + secret_status(name))
    return 0


if __name__ == "__main__":
    sys.exit(main())
