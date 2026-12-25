import io
import json
import os
import re
import subprocess
import sys
import threading
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import jobq  # noqa: E402


@pytest.fixture
def q(tmp_path, monkeypatch):
    root = tmp_path / "q"
    home = tmp_path / "home"
    home.mkdir()
    for name in [n for n in os.environ if n.startswith("JOBQ_")]:
        monkeypatch.delenv(name)
    monkeypatch.setenv("HOME", str(home))  # keeps `bash -l` off the user's profile
    monkeypatch.setenv("JOBQ_DIR", str(root))
    monkeypatch.setenv("JOBQ_OWNER", "me")
    monkeypatch.setenv("JOBQ_WAIT_POLL_S", "0.05")
    monkeypatch.setenv("JOBQ_KILL_GRACE_S", "0.5")
    return jobq.queue_dir()


def job(q, job_id):
    return jobq.load_job(q, jobq.resolve(q, job_id))


def log(q, job_id):
    with open(jobq.log_path(q, job_id)) as f:
        return f.read()


def config(q, **values):
    with open(os.path.join(q, "config.json"), "w") as f:
        json.dump(values, f)


def script(path, body):
    path.write_text("#!/bin/bash\n" + body)
    path.chmod(0o755)
    return str(path)


def until(condition, seconds=8):
    end = time.monotonic() + seconds
    while not condition():
        assert time.monotonic() < end, "timed out"
        time.sleep(0.02)


def runner_thread(q):
    result = []
    thread = threading.Thread(target=lambda: result.append(jobq.run(q, once=True)), daemon=True)
    thread.start()
    return thread, result


def gone(pid):
    return jobq.pid_start(pid) is None


def test_id_and_name(q):
    job_id = jobq.submit("my job/ü " + "x" * 60, cmd="true")
    assert re.fullmatch(r"\d{8}-\d{6}-[0-9a-f]{4}-[A-Za-z0-9_.-]{40}", job_id)
    assert job(q, job_id)["name"].startswith("my_job___")


def test_submit_argv_file_stdin(q, tmp_path, monkeypatch, capsys):
    assert jobq.main(["submit", "--name", "a", "--env", "X=1", "Y=two words", "--", "echo", "a b", "$X"]) == 0
    first = capsys.readouterr().out.strip()
    assert job(q, first)["cmd"] == "echo 'a b' '$X'"
    assert job(q, first)["env"] == {"X": "1", "Y": "two words"}
    source = tmp_path / "s.sh"
    source.write_text('echo "file $PWD"\n')
    assert jobq.main(["submit", "--name", "b", "--cwd", str(tmp_path), "--script", str(source)]) == 0
    second = capsys.readouterr().out.strip()
    source.unlink()
    monkeypatch.setattr(sys, "stdin", io.StringIO('echo "from stdin \'quoted\'"\n'))
    assert jobq.main(["submit", "--name", "c", "--script", "-"]) == 0
    third = capsys.readouterr().out.strip()
    for _ in range(3):
        assert jobq.main(["run", "--once"]) == 0
    assert "\na b $X\n" in log(q, first)
    assert "file %s" % os.path.realpath(str(tmp_path)) in log(q, second)
    assert "from stdin 'quoted'" in log(q, third)
    assert jobq.main(["run", "--once"]) == 1


def test_order_priority_then_time(q, tmp_path):
    out = tmp_path / "order"
    for name, prio in (("late", 50), ("later", 50), ("first", 10)):
        jobq.submit(name, cmd="echo %s >> %s" % (name, out), priority=prio)
    while jobq.run(q, once=True) == 0:
        pass
    assert out.read_text().split() == ["first", "late", "later"]


def test_after_waits_and_cancels_the_chain(q):
    base = jobq.submit("base", cmd="false", priority=60)
    child = jobq.submit("child", cmd="true", after=["base"], priority=1)
    grandchild = jobq.submit("grandchild", cmd="true", after=[child], priority=1)
    ok = jobq.submit("ok", cmd="true", priority=70)
    dependant = jobq.submit("dependant", cmd="true", after=[ok], priority=1)
    assert jobq.run(q, once=True) == 0
    assert job(q, base)["state"] == "failed"
    assert job(q, child)["waiting"] == "after " + base
    assert jobq.run(q, once=True) == 0
    assert job(q, child)["state"] == "cancelled"
    assert job(q, child)["reason"] == "after %s failed" % base
    assert job(q, grandchild)["reason"] == "after %s cancelled" % child
    assert job(q, ok)["state"] == "done" and job(q, dependant)["state"] == "queued"
    assert jobq.run(q, once=True) == 0
    assert job(q, dependant)["state"] == "done"


def test_unmet_needs_are_skipped(q, monkeypatch):
    monkeypatch.setenv("JOBQ_FAKE_VRAM_MB", "5120")
    monkeypatch.setenv("JOBQ_FAKE_RAM_GB", "8")
    monkeypatch.setattr(jobq, "disk_free_gb", lambda path: 80.0)
    vram = jobq.submit("vram", cmd="true", needs={"vram_free_mb": 9500})
    ram = jobq.submit("ram", cmd="true", needs={"ram_free_gb": 16})
    disk = jobq.submit("disk", cmd="true", needs={"disk_free_gb": {"/data": 100}})
    fits = jobq.submit("fits", cmd="true", needs={"vram_free_mb": 1000, "ram_free_gb": 1})
    assert jobq.run(q, once=True) == 0
    assert job(q, fits)["state"] == "done"
    assert job(q, vram)["waiting"] == "vram 5120 < 9500 MiB"
    assert job(q, ram)["waiting"] == "ram 8.0 < 16 GB"
    assert job(q, disk)["waiting"] == "disk /data 80 < 100 GB"
    monkeypatch.setenv("JOBQ_FAKE_VRAM_MB", "none")
    assert jobq.run(q, once=True) == 1
    assert job(q, vram)["waiting"] == "no nvidia-smi"


def test_need_options(q, capsys):
    assert jobq.main(["submit", "--name", "n", "--need-vram", "10", "--need-ram", "2", "--need-disk", "/a:5", "/b:6",
                      "--", "true"]) == 0
    needs = job(q, capsys.readouterr().out.strip())["needs"]
    assert needs == {"vram_free_mb": 10, "ram_free_gb": 2.0, "disk_free_gb": {"/a": 5.0, "/b": 6.0}}
    assert jobq.main(["submit", "--name", "n", "--need-disk", "5", "--", "true"]) == 2


def test_wrapper_is_used(q, tmp_path):
    marker = tmp_path / "marker"
    config(q, wrapper=[script(tmp_path / "wrap.sh", 'echo wrapped >> %s\nexec "$@"\n' % marker)])
    jobq.submit("w", cmd="true")
    assert jobq.run(q, once=True) == 0
    assert marker.read_text() == "wrapped\n" and job(q, "w")["state"] == "done"
    jobq.submit("bare", cmd="true", wrapper=[])
    assert jobq.run(q, once=True) == 0
    assert marker.read_text() == "wrapped\n" and job(q, "bare")["state"] == "done"


def test_recheck_inside_wrapper_requeues(q, tmp_path, monkeypatch):
    monkeypatch.setenv("JOBQ_FAKE_VRAM_MB", "20000")
    config(q, wrapper=[script(tmp_path / "wrap.sh", 'JOBQ_FAKE_VRAM_MB=100 exec "$@"\n')])
    ran = tmp_path / "ran"
    jobq.submit("v", cmd="touch %s" % ran, needs={"vram_free_mb": 9500})
    assert jobq.run(q, once=True) == 1
    again = job(q, "v")
    assert again["state"] == "queued" and again["waiting"] == "vram 100 < 9500 MiB" and again["rc"] is None
    assert not ran.exists()


def test_command_exit_75_is_a_failure_and_broken_wrapper_fails(q, tmp_path):
    jobq.submit("e", cmd="exit 75")
    assert jobq.run(q, once=True) == 0
    assert job(q, "e")["state"] == "failed" and job(q, "e")["rc"] == 75
    jobq.submit("broken", cmd="true", wrapper=[script(tmp_path / "bad.sh", "exit 3\n")])
    assert jobq.run(q, once=True) == 0
    assert job(q, "broken")["state"] == "failed" and "wrapper exited 3" in job(q, "broken")["reason"]
    jobq.submit("absent", cmd="true", wrapper=[str(tmp_path / "nothing")])
    assert jobq.run(q, once=True) == 0
    assert job(q, "absent")["state"] == "failed"


def test_rc_and_log(q):
    good = jobq.submit("good", cmd="echo out; echo err >&2")
    bad = jobq.submit("bad", cmd="echo oops; exit 3")
    jobq.run(q, once=True)
    jobq.run(q, once=True)
    assert (job(q, good)["state"], job(q, good)["rc"]) == ("done", 0)
    assert (job(q, bad)["state"], job(q, bad)["rc"]) == ("failed", 3)
    assert good + ": echo out" in log(q, good).splitlines()[0]
    assert "\nout\n" in log(q, good) and "\nerr\n" in log(q, good)
    assert "oops" in log(q, bad)
    done = job(q, good)
    assert done["started"] and done["ended"] and done["pid"] == done["pgid"] and done["pid_start"]


def test_timeout(q):
    jobq.submit("t", cmd="trap '' TERM; sleep 30", timeout_s=0.5)
    start = time.monotonic()
    assert jobq.run(q, once=True) == 0
    assert time.monotonic() - start < 8
    assert (job(q, "t")["state"], job(q, "t")["reason"]) == ("failed", "timeout")
    until(lambda: not jobq.signal_group(job(q, "t")["pgid"], 0))


def test_cancel_queued_and_owner(q, capsys):
    job_id = jobq.submit("c", cmd="true", owner="alice")
    assert jobq.main(["cancel", "c"]) == 2
    assert "belongs to alice" in capsys.readouterr().err
    assert job(q, job_id)["state"] == "queued"
    assert jobq.main(["cancel", "c", "--force"]) == 0
    assert job(q, job_id)["state"] == "cancelled"
    assert jobq.main(["cancel", "c", "--owner", "alice"]) == 2
    own = jobq.submit("d", cmd="true", owner="alice")
    assert jobq.main(["cancel", own, "--owner", "alice"]) == 0
    assert jobq.run(q, once=True) == 1


def test_cancel_running(q, tmp_path):
    child = tmp_path / "child"
    job_id = jobq.submit("r", cmd="bash -c 'trap \"\" TERM; sleep 30' & echo $! > %s; wait" % child)
    thread, result = runner_thread(q)
    until(lambda: job(q, job_id)["state"] == "running" and child.exists() and child.read_text().strip())
    jobq.cancel(job_id)
    thread.join(8)
    assert result == [0]
    assert job(q, job_id)["state"] == "cancelled" and job(q, job_id)["reason"] == "cancelled by me"
    until(lambda: gone(job(q, job_id)["pid"]) and gone(int(child.read_text())))


def test_cancel_while_wrapper_waits(q, tmp_path):
    ran = tmp_path / "ran"
    job_id = jobq.submit("w", cmd="touch %s" % ran, wrapper=[script(tmp_path / "slow.sh", 'sleep 30\nexec "$@"\n')])
    thread, result = runner_thread(q)
    until(lambda: jobq.live_runner(q))
    time.sleep(0.2)
    jobq.cancel(job_id)
    thread.join(8)
    assert not thread.is_alive() and job(q, job_id)["state"] == "cancelled" and not ran.exists()


def test_wait_exit_codes_and_second_runner(q, capsys):
    slow = jobq.submit("slow", cmd="sleep 1")
    assert jobq.main(["wait", "slow", "--timeout", "0.1"]) == 124
    thread, _ = runner_thread(q)
    until(lambda: job(q, slow)["state"] == "running")
    assert jobq.run(q, once=True) == 2
    assert "runner alive" in jobq.status(q)
    capsys.readouterr()
    assert jobq.main(["wait", "slow"]) == 0
    assert capsys.readouterr().out == "%s done rc=0\n" % slow
    thread.join(8)
    jobq.submit("bad", cmd="false")
    jobq.run(q, once=True)
    assert jobq.main(["wait", "slow", "bad"]) == 1
    assert jobq.main(["wait", "nothing"]) == 2


def test_recovery_of_dead_and_live_jobs(q):
    dead = subprocess.Popen(["true"])
    start = jobq.pid_start(dead.pid) or "1"
    dead.wait()
    lost = jobq.submit("lost", cmd="true")
    jobq.update_job(q, lost, state="running", pid=dead.pid, pgid=dead.pid, pid_start=start, started=jobq.now())
    jobq.submit("next", cmd="true")
    assert jobq.run(q, once=True) == 0
    assert (job(q, lost)["state"], job(q, lost)["reason"]) == ("failed", "runner died")
    assert job(q, "next")["state"] == "done"
    alive = subprocess.Popen(["sleep", "30"], start_new_session=True)
    try:
        held = jobq.submit("held", cmd="true")
        jobq.update_job(q, held, state="running", pid=alive.pid, pgid=alive.pid,
                        pid_start=jobq.pid_start(alive.pid), started=jobq.now())
        jobq.submit("behind", cmd="true")
        assert jobq.run(q, once=True) == 1
        assert job(q, held)["state"] == "running" and job(q, "behind")["state"] == "queued"
    finally:
        alive.kill()
        alive.wait()


def test_cancel_never_signals_a_reused_pid(q):
    other = subprocess.Popen(["sleep", "30"], start_new_session=True)
    try:
        job_id = jobq.submit("reused", cmd="true")
        jobq.update_job(q, job_id, state="running", pid=other.pid, pgid=other.pid, pid_start="not this one")
        jobq.cancel(job_id)
        assert other.poll() is None and job(q, job_id)["state"] == "cancelled"
    finally:
        other.kill()
        other.wait()


def test_stop(q):
    jobq.submit("s", cmd="true")
    open(os.path.join(q, "STOP"), "w").close()
    assert jobq.run(q) == 0
    assert job(q, "s")["state"] == "queued" and os.path.exists(os.path.join(q, "STOP"))
    assert not os.path.exists(os.path.join(q, "runner.pid"))


def test_unique_prefix_and_substring(q, capsys):
    one = jobq.submit("render-a", cmd="true")
    jobq.submit("render-b", cmd="true")
    assert jobq.resolve(q, "render-a") == one
    assert jobq.resolve(q, one[:-1]) == one
    assert jobq.main(["show", "render"]) == 2
    err = capsys.readouterr().err
    assert "ambiguous" in err and "render-a" in err and "render-b" in err
    assert jobq.main(["show", "r-a"]) == 0
    assert json.loads(capsys.readouterr().out)["id"] == one


def test_busy_cmd_and_floor_block(q, tmp_path, monkeypatch):
    flag = tmp_path / "busy"
    flag.touch()
    config(q, busy_cmd="test -e %s" % flag, floor_gb={str(tmp_path): 100})
    monkeypatch.setenv("JOBQ_FAKE_DISK_GB", "80")
    jobq.submit("b", cmd="true")
    assert jobq.run(q, once=True) == 1
    assert job(q, "b")["waiting"] == "busy: test -e %s" % flag
    assert "; busy;" in jobq.status(q)
    flag.unlink()
    assert jobq.run(q, once=True) == 1
    assert job(q, "b")["waiting"] == "disk %s 80 < 100 GB" % tmp_path
    monkeypatch.setenv("JOBQ_FAKE_DISK_GB", "200")
    assert jobq.run(q, once=True) == 0


def test_list_log_and_no_tmp_left(q, capsys):
    done = jobq.submit("done", cmd="echo one; echo two")
    jobq.run(q, once=True)
    queued = jobq.submit("queued", cmd="true")
    capsys.readouterr()
    jobq.main(["list", "--json"])
    assert [j["id"] for j in json.loads(capsys.readouterr().out)] == [queued]
    jobq.main(["list", "--all", "--json"])
    assert [j["id"] for j in json.loads(capsys.readouterr().out)] == [done, queued]
    jobq.main(["list", "--all"])
    lines = capsys.readouterr().out.splitlines()
    assert len(lines) == 2 and lines[0].startswith(done + " done") and "rc=0" in lines[0]
    assert jobq.main(["log", "done", "-n", "1"]) == 0
    assert capsys.readouterr().out == "two\n"
    assert jobq.main(["log", "done", "-f"]) == 0
    assert "one\ntwo\n" in capsys.readouterr().out
    assert not [f for _, _, files in os.walk(q) for f in files if f.endswith(".tmp")]


def test_log_limit(q):
    config(q, max_log_mb=0.01)
    jobq.submit("big", cmd="for i in $(seq 3000); do echo line-$i; done")
    jobq.run(q, once=True)
    text = log(q, jobq.resolve(q, "big"))
    assert len(text) < 11000 and text.startswith("[jobq: earlier output trimmed]") and "line-3000" in text


def test_a_whole_name_is_not_ambiguous_with_a_longer_one(q):
    first = jobq.submit("views", cmd="true", root=q)
    longer = jobq.submit("views-win", cmd="true", root=q)
    again = jobq.submit("views", cmd="true", root=q)
    assert jobq.resolve(q, "views") == again and jobq.resolve(q, "views-win") == longer
    assert jobq.resolve(q, first) == first
