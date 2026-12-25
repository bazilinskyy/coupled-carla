#!/usr/bin/env python3
"""jobq: a small file-based queue for long machine jobs, one runner per machine (Linux and macOS, stdlib only).

The queue lives in $JOBQ_DIR (default ~/jobq): config.json, jobs/<id>.json, logs/<id>.log, runner.pid, STOP.
An ID may be given as the job's name (the newest job of that name), or any unique prefix or substring of the id.

  python3 ~/jobq/jobq.py run                                   # the runner (in tmux); `touch ~/jobq/STOP` ends it
  python3 jobq.py submit --name bake --need-vram 9500 -- ./bake.sh eindhoven      # prints the new job's id
  ssh host python3 jobq/jobq.py submit --name stills --script - < local.sh         # no quoting trouble
  python3 jobq.py submit --name film --after bake --timeout 7200 --env RES=4k --cwd ~/repo -- python3 film.py
  python3 jobq.py wait bake film                               # silent; exit 0 done, 1 failed/cancelled
  python3 jobq.py list --all                                   # or --json
  python3 jobq.py log film -f
  python3 jobq.py show film
  python3 jobq.py cancel film                                  # own jobs only, unless --force
  python3 jobq.py status

config.json (all keys optional):
  {"wrapper": ["~/st2/lock.sh"], "busy_cmd": "pgrep -f '[a]lam-' >/dev/null",
   "floor_gb": {"/mnt/data": 100}, "poll_s": 15, "max_log_mb": 50}
The job runs under `wrapper` (the machine's own lock script); busy_cmd (exit 0 = start nothing) and the job's needs
are checked before the wrapper and again inside it. Write busy_cmd's pgrep pattern so it cannot match itself.
"""
import argparse
import contextlib
import datetime
import fcntl
import getpass
import json
import os
import re
import secrets
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time

FINISHED = ("done", "failed", "cancelled")
NOT_READY = 75  # _exec: needs or busy_cmd not satisfied inside the wrapper
NOT_MINE = 76  # _exec: the job is no longer queued, or the runner that asked for it is gone
DEFAULT_CONFIG = {"wrapper": [], "busy_cmd": "", "floor_gb": {}, "poll_s": 15, "max_log_mb": 50}


class JobError(Exception):
    pass


def queue_dir(root=None):
    root = root or os.environ.get("JOBQ_DIR") or "~/jobq"
    root = os.path.abspath(os.path.expanduser(root))
    for sub in ("jobs", "logs"):
        os.makedirs(os.path.join(root, sub), exist_ok=True)
    return root


def job_path(root, job_id, ext=".json"):
    return os.path.join(root, "jobs", job_id + ext)


def log_path(root, job_id):
    return os.path.join(root, "logs", job_id + ".log")


def write_atomic(path, text):
    tmp = "%s.%d.%d.tmp" % (path, os.getpid(), threading.get_ident())
    with open(tmp, "w") as f:
        f.write(text)
    os.replace(tmp, path)


def read_json(path, default=None):
    try:
        with open(path) as f:
            return json.load(f)
    except FileNotFoundError:
        return default


def now():
    return datetime.datetime.now().isoformat(timespec="seconds")


@contextlib.contextmanager
def locked(root):
    """Serialises read-modify-write of job files between submitters, the runner, _exec and cancel."""
    with open(os.path.join(root, ".lock"), "a") as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        yield


def save_job(root, job):
    write_atomic(job_path(root, job["id"]), json.dumps(job, indent=1) + "\n")


def load_job(root, job_id):
    job = read_json(job_path(root, job_id))
    if job is None:
        raise JobError("no such job: %s" % job_id)
    return job


def update_job(root, job_id, only_state=None, **fields):
    """Set fields on a job, optionally only while it is in only_state. Returns the job as it is afterwards."""
    with locked(root):
        job = load_job(root, job_id)
        if only_state is None or job["state"] == only_state:
            if any(job.get(k) != v for k, v in fields.items()):
                job.update(fields)
                save_job(root, job)
        return job


def job_ids(root):
    return sorted(n[:-5] for n in os.listdir(os.path.join(root, "jobs")) if n.endswith(".json"))


def all_jobs(root):
    return [j for j in (read_json(job_path(root, i)) for i in job_ids(root)) if j]


def resolve(root, text):
    ids = job_ids(root)
    if text in ids:
        return text
    named = [i for i in ids if i.split("-", 3)[-1] == text]    # the job's whole name: "bake" is not "bake2"
    if named:
        return max(named, key=lambda i: load_job(root, i).get("submitted_ns", 0))   # of several, the newest
    matches = [i for i in ids if i.startswith(text)]
    if len(matches) != 1:
        matches = [i for i in ids if text in i]
    if len(matches) == 1 and text:
        return matches[0]
    if not matches or not text:
        raise JobError("no such job: %s" % text)
    raise JobError("ambiguous id %s, matches:\n  %s" % (text, "\n  ".join(matches)))


def load_config(root):
    config = dict(DEFAULT_CONFIG)
    config.update(read_json(os.path.join(root, "config.json"), {}))
    return config


# ---- probes (the JOBQ_FAKE_* variables are for tests) ----

def vram_free_mb():
    """Free VRAM of the fullest GPU in MiB; None when nvidia-smi cannot tell."""
    fake = os.environ.get("JOBQ_FAKE_VRAM_MB")
    if fake is not None:
        return None if fake == "none" else int(fake)
    try:
        out = subprocess.check_output(["nvidia-smi", "--query-gpu=memory.free", "--format=csv,noheader,nounits"],
                                      stderr=subprocess.DEVNULL, timeout=60)
        return min(int(x) for x in out.decode().split())
    except (OSError, ValueError, subprocess.SubprocessError):
        return None


def ram_free_gb():
    """MemAvailable in GB; None where /proc/meminfo does not exist (macOS)."""
    fake = os.environ.get("JOBQ_FAKE_RAM_GB")
    if fake is not None:
        return float(fake)
    try:
        with open("/proc/meminfo") as f:
            for line in f:
                if line.startswith("MemAvailable:"):
                    return int(line.split()[1]) / 1024 ** 2
    except OSError:
        pass
    return None


def disk_free_gb(path):
    """Free space in GB; None when the path cannot be read."""
    fake = os.environ.get("JOBQ_FAKE_DISK_GB")
    if fake is not None:
        return float(fake)
    try:
        return shutil.disk_usage(os.path.expanduser(path)).free / 1024 ** 3
    except OSError:
        return None


def is_busy(config):
    if not config["busy_cmd"]:
        return False
    try:
        # bash execs a last simple command, so `pgrep -f x` does not find the shell that runs it
        return subprocess.call(["bash", "-c", config["busy_cmd"]], stdin=subprocess.DEVNULL,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=60) == 0
    except subprocess.TimeoutExpired:
        return True


def low_disk(wanted):
    for path, need in wanted.items():
        free = disk_free_gb(path)
        if free is None:
            return "disk %s not readable" % path
        if free < need:
            return "disk %s %d < %g GB" % (path, free, need)
    return None


def not_ready(job, config):
    """Why the job cannot start now (busy_cmd, floor_gb, needs), or None."""
    if is_busy(config):
        return "busy: %s" % config["busy_cmd"]
    reason = low_disk(config["floor_gb"])
    if reason:
        return reason
    needs = job.get("needs") or {}
    if needs.get("vram_free_mb"):
        free = vram_free_mb()
        if free is None:
            return "no nvidia-smi"
        if free < needs["vram_free_mb"]:
            return "vram %d < %d MiB" % (free, needs["vram_free_mb"])
    if needs.get("ram_free_gb"):
        free = ram_free_gb()
        if free is not None and free < needs["ram_free_gb"]:
            return "ram %.1f < %g GB" % (free, needs["ram_free_gb"])
    return low_disk(needs.get("disk_free_gb") or {})


# ---- processes ----

def pid_start(pid):
    """The process's start time as the system reports it; None when it is gone or a zombie."""
    if not pid:
        return None
    if sys.platform.startswith("linux"):
        try:
            with open("/proc/%d/stat" % pid) as f:
                fields = f.read().rsplit(")", 1)[1].split()  # from field 3 on; the name may hold spaces
        except OSError:
            return None
        return None if fields[0] == "Z" else fields[19]
    env = dict(os.environ, LC_ALL="C", TZ="UTC0")
    try:
        out = subprocess.check_output(["ps", "-o", "stat=,lstart=", "-p", str(pid)], env=env).decode().split()
    except (OSError, subprocess.CalledProcessError):
        return None
    return None if not out or out[0].startswith("Z") else " ".join(out[1:])


def same_process(pid, start):
    return bool(start) and pid_start(pid) == start


def job_alive(job):
    """The command, or the _exec that will record its result, is still there."""
    return (same_process(job.get("pid"), job.get("pid_start"))
            or same_process(job.get("exec_pid"), job.get("exec_start")))


def signal_group(pgid, sig):
    """False when the group is gone."""
    try:
        os.killpg(pgid, sig)
    except ProcessLookupError:
        return False
    except PermissionError:  # macOS: a group of only unreaped zombies
        pass
    return True


def kill_group(pgid, reap=lambda: None):
    """SIGTERM, then SIGKILL after the grace time. The caller has checked that the group is the job's."""
    grace = float(os.environ.get("JOBQ_KILL_GRACE_S", 20))
    if not signal_group(pgid, signal.SIGTERM):
        return
    end = time.monotonic() + grace
    while time.monotonic() < end:
        reap()
        if not signal_group(pgid, 0):
            return
        time.sleep(0.05)
    signal_group(pgid, signal.SIGKILL)


# ---- submit ----

def clean_name(name):
    return re.sub(r"[^A-Za-z0-9_.-]", "_", name)[:40] or "job"


def submit(name, cmd=None, script=None, owner=None, priority=50, after=(), needs=None, timeout_s=None,
           cwd=None, env=None, wrapper=None, root=None):
    """Queue a job and return its id. Give cmd (a shell string) or script (the text of a bash script)."""
    root = queue_dir(root)
    if (cmd is None) == (script is None):
        raise JobError("give a command or a script, not both")
    after = [resolve(root, a) for a in after]
    name = clean_name(name)
    job_id = "%s-%s-%s" % (time.strftime("%Y%m%d-%H%M%S"), secrets.token_hex(2), name)
    job = {"id": job_id, "name": name, "owner": owner or default_owner(), "cmd": cmd, "script": None,
           "cwd": os.path.abspath(os.path.expanduser(cwd)) if cwd else None, "env": env or {},
           "priority": priority, "after": after, "needs": needs or {}, "timeout_s": timeout_s,
           "wrapper": wrapper, "state": "queued", "submitted": now(), "submitted_ns": time.time_ns(),
           "started": None, "ended": None, "rc": None, "pid": None, "pgid": None, "pid_start": None,
           "waiting": None, "reason": None}
    if script is not None:
        job["script"] = job_path(root, job_id, ".sh")
        write_atomic(job["script"], script)
    with locked(root):
        save_job(root, job)
    return job_id


def default_owner():
    return os.environ.get("JOBQ_OWNER") or getpass.getuser()


# ---- running a job (inside the wrapper) ----

def trim_log(path, max_mb):
    """Keep the newest half once a log passes the limit; the writer appends, so it carries on at the new end."""
    limit = int(max_mb * 1024 * 1024)
    with contextlib.suppress(OSError):
        if limit <= 0 or os.path.getsize(path) <= limit:
            return
        with open(path, "r+b") as f:
            f.seek(-(limit // 2), os.SEEK_END)
            tail = f.read()
            f.seek(0)
            f.write(b"[jobq: earlier output trimmed]\n" + tail)
            f.truncate()


def start_command(root, job):
    """Start the job's command in its own session and record it. Called with the queue locked."""
    argv = ["bash", job["script"]] if job["script"] else ["bash", "-lc", job["cmd"]]
    env = dict(os.environ, **job["env"])
    env.pop("JOBQ_RUNNER", None)
    with open(log_path(root, job["id"]), "ab", buffering=0) as log:
        what = " ".join((job["cmd"] or job["script"]).split())
        log.write(("=== %s %s: %s\n" % (now(), job["id"], what)).encode())
        # close_fds=False: the command inherits the wrapper's lock descriptor, so the lock lasts as long as it does
        proc = subprocess.Popen(argv, cwd=job["cwd"] or os.path.expanduser("~"), env=env, stdin=subprocess.DEVNULL,
                                stdout=log, stderr=log, start_new_session=True, close_fds=False)
    job.update(state="running", started=now(), waiting=None, pid=proc.pid, pgid=proc.pid,
               pid_start=pid_start(proc.pid), exec_pid=os.getpid(), exec_start=pid_start(os.getpid()))
    save_job(root, job)
    return proc


def supervise(root, job, proc, config):
    """Wait for the command, enforcing the timeout and the log limit; returns True when it timed out."""
    deadline = time.monotonic() + job["timeout_s"] if job["timeout_s"] else None
    log = log_path(root, job["id"])
    while True:
        left = 5 if deadline is None else max(0, min(5, deadline - time.monotonic()))
        try:
            proc.wait(timeout=left)
            return False
        except subprocess.TimeoutExpired:
            trim_log(log, config["max_log_mb"])
        if deadline is not None and time.monotonic() >= deadline:
            kill_group(proc.pid, reap=proc.poll)
            proc.wait()
            return True


def exec_job(root, job_id):
    """`_exec`: run under the wrapper; re-check, run the command, record the result, return its exit code."""
    config = load_config(root)
    reason = not_ready(load_job(root, job_id), config)
    with locked(root):
        job = load_job(root, job_id)
        runner = os.environ.get("JOBQ_RUNNER")
        if job["state"] != "queued" or (runner and runner != runner_token(root)):
            return NOT_MINE
        if reason:
            job["waiting"] = reason
            save_job(root, job)
            return NOT_READY
        try:
            proc = start_command(root, job)
        except (OSError, ValueError) as error:
            job.update(state="failed", ended=now(), rc=127, reason="cannot start: %s" % error)
            save_job(root, job)
            return 127
    timed_out = supervise(root, job, proc, config)
    rc = proc.returncode if proc.returncode >= 0 else 128 - proc.returncode
    if load_job(root, job_id).get("cancel_requested"):
        kill_group(proc.pid)  # whatever of the group outlived its leader
    with locked(root):
        job = load_job(root, job_id)
        if job.get("cancel_requested"):
            state, reason = "cancelled", job["reason"]
        elif timed_out:
            state, reason = "failed", "timeout"
        else:
            state, reason = ("done" if rc == 0 else "failed"), None
        job.update(state=state, reason=reason, rc=rc, ended=now())
        save_job(root, job)
    trim_log(log_path(root, job_id), config["max_log_mb"])
    return rc


# ---- the runner ----

def pid_file(root):
    return os.path.join(root, "runner.pid")


def live_runner(root):
    """The pid of the running runner, or None."""
    info = read_json(pid_file(root))
    if info and same_process(info["pid"], info["start"]):
        return info["pid"]
    return None


def runner_token(root):
    info = read_json(pid_file(root))
    return "%s %s" % (info["pid"], info["start"]) if info else ""


def drop_after_failures(root):
    """Cancel queued jobs that wait for one that will never be done, down the whole chain."""
    changed = True
    while changed:
        changed = False
        for job in all_jobs(root):
            if job["state"] != "queued":
                continue
            for dep in job["after"]:
                other = read_json(job_path(root, dep))
                state = other["state"] if other else "missing"
                if state in ("failed", "cancelled", "missing"):
                    update_job(root, job["id"], "queued", state="cancelled", ended=now(),
                               reason="after %s %s" % (dep, state), waiting=None)
                    changed = True
                    break


def pick(root, config):
    """The first queued job, by (priority, submitted), that may start now; records why others wait."""
    drop_after_failures(root)
    jobs = all_jobs(root)
    state = {j["id"]: j["state"] for j in jobs}
    queued = sorted((j for j in jobs if j["state"] == "queued"),
                    key=lambda j: (j["priority"], j["submitted_ns"], j["id"]))
    for job in queued:
        unmet = [a for a in job["after"] if state.get(a) != "done"]
        reason = "after %s" % unmet[0] if unmet else not_ready(job, config)
        if reason is None:
            return job
        update_job(root, job["id"], "queued", waiting=reason)
    return None


def settle(root, job_id, rc):
    """Put the job in order after its wrapper ended. True when its command was started."""
    with locked(root):
        job = load_job(root, job_id)
        if job["state"] == "queued":
            if rc in (NOT_READY, NOT_MINE):
                return False
            job.update(state="failed", rc=rc, ended=now(),
                       reason="wrapper exited %s without starting the job" % rc)
        elif job["state"] == "running" and not job_alive(job):
            state = "cancelled" if job.get("cancel_requested") else "failed"
            job.update(state=state, rc=rc, ended=now(), reason=job["reason"] or "exec process died")
        else:
            return job["started"] is not None
        save_job(root, job)
        return True


def run_job(root, job, config):
    wrapper = job["wrapper"] if job["wrapper"] is not None else config["wrapper"]
    argv = [os.path.expanduser(w) for w in wrapper]
    argv += [sys.executable, os.path.abspath(__file__), "_exec", job["id"]]
    env = dict(os.environ, JOBQ_DIR=root, JOBQ_RUNNER=runner_token(root))
    try:
        with open(log_path(root, job["id"]), "ab") as log:
            proc = subprocess.Popen(argv, env=env, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
                                    start_new_session=True)
    except OSError as error:
        update_job(root, job["id"], "queued", state="failed", ended=now(), reason="wrapper: %s" % error)
        return True
    while True:
        try:
            return settle(root, job["id"], proc.wait(timeout=0.5))
        except subprocess.TimeoutExpired:
            # cancelled while the wrapper still waits for its lock: our own child, and _exec would not start it
            current = load_job(root, job["id"])
            if current["state"] == "cancelled" and not current["started"]:
                kill_group(proc.pid, reap=proc.poll)


def recover(root):
    """Settle jobs left `running` by a dead runner. True while one of them is still alive."""
    alive = False
    for job in all_jobs(root):
        if job["state"] != "running":
            continue
        if job_alive(job):
            alive = True
            continue
        with locked(root):
            job = load_job(root, job["id"])
            if job["state"] == "running":
                state = "cancelled" if job.get("cancel_requested") else "failed"
                job.update(state=state, ended=now(), reason=job["reason"] or "runner died")
                save_job(root, job)
    return alive


def run(root=None, once=False):
    """The runner. Returns 0; 1 when `once` found nothing to run; 2 when another runner is alive."""
    root = queue_dir(root)
    with locked(root):
        other = live_runner(root)
        if other:
            print("jobq: a runner is already alive (pid %d)" % other, file=sys.stderr)
            return 2
        write_atomic(pid_file(root), json.dumps({"pid": os.getpid(), "start": pid_start(os.getpid())}))
    try:
        while not os.path.exists(os.path.join(root, "STOP")):
            config = load_config(root)
            job = None if recover(root) else pick(root, config)
            started = run_job(root, job, config) if job else False
            if once:
                return 0 if started else 1
            if not started:
                time.sleep(config["poll_s"])
        return 1 if once else 0
    finally:
        with contextlib.suppress(FileNotFoundError):
            os.remove(pid_file(root))


# ---- the other commands ----

def cancel(job_id, owner=None, force=False, root=None):
    root = queue_dir(root)
    job_id = resolve(root, job_id)
    owner = owner or default_owner()
    with locked(root):
        job = load_job(root, job_id)
        if job["owner"] != owner and not force:
            raise JobError("%s belongs to %s, not %s (use --force)" % (job_id, job["owner"], owner))
        if job["state"] in FINISHED:
            raise JobError("%s is already %s" % (job_id, job["state"]))
        job["reason"] = "cancelled by %s" % owner
        if job["state"] == "queued":
            job.update(state="cancelled", ended=now(), waiting=None)
        else:
            job["cancel_requested"] = True
        save_job(root, job)
    if job["state"] != "running":
        return job_id
    if same_process(job["pid"], job["pid_start"]):
        kill_group(job["pgid"])
    end = time.monotonic() + 10
    while time.monotonic() < end and job_alive(load_job(root, job_id)):
        time.sleep(0.05)
    if not job_alive(load_job(root, job_id)):
        update_job(root, job_id, "running", state="cancelled", ended=now())
    return job_id


def wait(ids, timeout=None, root=None):
    """Block until all jobs are finished; returns 0 (all done), 1 (some not) or 124 (timeout)."""
    root = queue_dir(root)
    ids = [resolve(root, i) for i in ids]
    poll = float(os.environ.get("JOBQ_WAIT_POLL_S", 5))
    end = None if timeout is None else time.monotonic() + timeout
    while True:
        jobs = [load_job(root, i) for i in ids]
        if all(j["state"] in FINISHED for j in jobs):
            break
        if end is not None and time.monotonic() >= end:
            break
        time.sleep(poll if end is None else max(0, min(poll, end - time.monotonic())))
    for job in jobs:
        print("%s %s rc=%s" % (job["id"], job["state"], job["rc"]))
    if not all(j["state"] in FINISHED for j in jobs):
        return 124
    return 0 if all(j["state"] == "done" for j in jobs) else 1


def seconds_since(start, end=None):
    stop = datetime.datetime.fromisoformat(end) if end else datetime.datetime.now()
    return max(0, int((stop - datetime.datetime.fromisoformat(start)).total_seconds()))


def span(seconds):
    hours, rest = divmod(seconds, 3600)
    return "%dh%02dm" % (hours, rest // 60) if hours else "%dm%02ds" % divmod(rest, 60)


def list_jobs(show_all=False, root=None):
    """Running and queued jobs; with show_all also the last 30 finished, oldest first."""
    jobs = all_jobs(queue_dir(root))
    active = sorted((j for j in jobs if j["state"] not in FINISHED),
                    key=lambda j: (j["state"] != "running", j["priority"], j["submitted_ns"]))
    if not show_all:
        return active
    done = sorted((j for j in jobs if j["state"] in FINISHED), key=lambda j: (j["ended"] or "", j["submitted_ns"]))
    return done[-30:] + active


def job_line(job):
    if job["started"]:
        age = "ran " + span(seconds_since(job["started"], job["ended"]))
    else:
        age = "age " + span(seconds_since(job["submitted"], job["ended"]))
    note = job["reason"] or job["waiting"] or ""
    rc = "-" if job["rc"] is None else job["rc"]
    return ("%s %-9s %s p%d %s rc=%s %s" % (job["id"], job["state"], job["owner"], job["priority"], age, rc,
                                            note)).rstrip()


def show_log(job_id, lines=None, follow=False, root=None):
    root = queue_dir(root)
    job_id = resolve(root, job_id)
    path = log_path(root, job_id)
    out = sys.stdout
    position = 0
    first = True
    while True:
        finished = load_job(root, job_id)["state"] in FINISHED  # read before the log, so the end is not missed
        with contextlib.suppress(FileNotFoundError), open(path, "rb") as f:
            if os.fstat(f.fileno()).st_size < position:
                position = 0  # trimmed
            f.seek(position)
            data = f.read()
            position = f.tell()
            if first and lines is not None:
                data = b"".join(data.splitlines(True)[-lines:]) if lines > 0 else b""
            out.write(data.decode("utf-8", "replace"))
            out.flush()
        first = False
        if finished or not follow:
            return 0
        time.sleep(0.5)


def status(root=None):
    root = queue_dir(root)
    config = load_config(root)
    jobs = all_jobs(root)
    runner = live_runner(root)
    parts = ["runner alive (pid %d)" % runner if runner else "runner not running"]
    if os.path.exists(os.path.join(root, "STOP")):
        parts.append("STOP present")
    parts.append(" ".join("%s %d" % (s, sum(j["state"] == s for j in jobs)) for s in ("queued", "running") + FINISHED))
    parts.append("busy" if is_busy(config) else "not busy")
    vram, ram = vram_free_mb(), ram_free_gb()
    parts.append("vram n/a" if vram is None else "vram %d MiB" % vram)
    parts.append("ram n/a" if ram is None else "ram %.1f GB" % ram)
    for path in config["floor_gb"]:
        free = disk_free_gb(path)
        parts.append("disk %s n/a" % path if free is None else "disk %s %d GB" % (path, free))
    return "; ".join(parts)


# ---- command line ----

def build_parser():
    parser = argparse.ArgumentParser(prog="jobq", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("submit", help="queue a job (command after `--`, or --script)")
    p.add_argument("--name", required=True)
    p.add_argument("--owner")
    p.add_argument("--prio", type=int, default=50, help="lower runs first (default 50)")
    p.add_argument("--after", nargs="+", action="extend", default=[], metavar="ID")
    p.add_argument("--need-vram", type=int, metavar="MB")
    p.add_argument("--need-ram", type=float, metavar="GB")
    p.add_argument("--need-disk", nargs="+", action="extend", default=[], metavar="PATH:GB")
    p.add_argument("--timeout", type=float, metavar="S")
    p.add_argument("--cwd", help="default: the home folder")
    p.add_argument("--env", nargs="+", action="extend", default=[], metavar="K=V")
    p.add_argument("--no-wrapper", action="store_true")
    p.add_argument("--script", metavar="FILE", help="a bash script; - reads stdin")
    p = sub.add_parser("run", help="the runner")
    p.add_argument("--once", action="store_true")
    p = sub.add_parser("list", help="queued and running jobs")
    p.add_argument("--all", action="store_true")
    p.add_argument("--json", action="store_true")
    sub.add_parser("show", help="the job file").add_argument("id")
    p = sub.add_parser("log", help="a job's output")
    p.add_argument("id")
    p.add_argument("-n", type=int, metavar="LINES")
    p.add_argument("-f", action="store_true", help="follow until the job ends")
    p = sub.add_parser("wait", help="block until jobs finish")
    p.add_argument("ids", nargs="+", metavar="ID")
    p.add_argument("--timeout", type=float, metavar="S")
    p = sub.add_parser("cancel", help="cancel a queued or running job")
    p.add_argument("id")
    p.add_argument("--owner")
    p.add_argument("--force", action="store_true")
    sub.add_parser("status", help="one line about the runner and the machine")
    sub.add_parser("_exec").add_argument("id")
    return parser


def submit_args(args, command):
    needs = {}
    if args.need_vram:
        needs["vram_free_mb"] = args.need_vram
    if args.need_ram:
        needs["ram_free_gb"] = args.need_ram
    for item in args.need_disk:
        path, _, gb = item.rpartition(":")
        try:
            needs.setdefault("disk_free_gb", {})[path] = float(gb)
        except ValueError:
            path = ""
        if not path:
            raise JobError("--need-disk wants PATH:GB, not %s" % item)
    env = {}
    for item in args.env:
        key, eq, value = item.partition("=")
        if not eq or not key:
            raise JobError("--env wants K=V, not %s" % item)
        env[key] = value
    script = None
    if args.script == "-":
        script = sys.stdin.read()
    elif args.script:
        with open(args.script) as f:
            script = f.read()
    cmd = None
    if command:
        cmd = command[0] if len(command) == 1 else " ".join(shlex.quote(c) for c in command)
    return submit(args.name, cmd=cmd, script=script, owner=args.owner, priority=args.prio, after=args.after,
                  needs=needs, timeout_s=args.timeout, cwd=args.cwd, env=env,
                  wrapper=[] if args.no_wrapper else None)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    command = []
    if "--" in argv:  # split by hand: argparse treats `--` differently between Python versions
        cut = argv.index("--")
        argv, command = argv[:cut], argv[cut + 1:]
    parser = build_parser()
    args = parser.parse_args(argv)
    if command and args.command != "submit":
        parser.error("`--` is only for submit")
    try:
        if args.command == "submit":
            print(submit_args(args, command))
        elif args.command == "run":
            return run(once=args.once)
        elif args.command == "_exec":
            return exec_job(queue_dir(), args.id)
        elif args.command == "list":
            jobs = list_jobs(args.all)
            if args.json:
                print(json.dumps(jobs, indent=1))
            else:
                for job in jobs:
                    print(job_line(job))
        elif args.command == "show":
            root = queue_dir()
            print(json.dumps(load_job(root, resolve(root, args.id)), indent=1))
        elif args.command == "log":
            return show_log(args.id, args.n, args.f)
        elif args.command == "wait":
            return wait(args.ids, args.timeout)
        elif args.command == "cancel":
            print("cancelled %s" % cancel(args.id, args.owner, args.force))
        elif args.command == "status":
            print(status())
    except (JobError, OSError) as error:
        print("jobq: %s" % error, file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        return 130
    return 0


if __name__ == "__main__":
    sys.exit(main())
