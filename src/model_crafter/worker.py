"""One process that reads, scans and edits STEP files with OpenCascade, kept while the page is open.

    python -m model_crafter.worker            jobs on stdin, one JSON object a line; its log, then "RESULT {...}" for each

    {"do": "scan", "step", "out"}             the parts, their meshes and colours into OUT (step_parts.scan_doc, step_colors.read_doc)
    {"do": "hold", "step"}                    read, and kept for the edit that comes
    {"do": "edit" | "take", "step", "out", "job"}   assembly_edit's
    {"do": "show", "step", "out"}             scan's, of the edit just written to STEP, from memory: seen at once, checked by a scan after

Why it stays: reading a big STEP is most of the work (the reBot, 35 MB: 8 s). A file scanned here is still in memory when it is edited, so
an edit reads nothing but its own result. Why it is a process of its own: OpenCascade can fail hard on a bad shape; the page then says so,
and the next job starts another worker, which reads the file. It ends by itself when its server does, and after IDLE seconds without a
job (it holds the assembly: about 0.7 GB for the reBot).
"""
from __future__ import annotations

import json
import os
import re
import subprocess
import sys
import threading
from collections import deque
from pathlib import Path

IDLE = 900.0
TIMEOUT = 3600.0   # a job that takes longer is stopped
LARGE = 3.0   # GB: a worker that has grown to this ends after its job (OpenCascade keeps some memory of each file: about 30 MB of the reBot's)


def stamp(p) -> list[int]:
    st = os.stat(p)
    return [st.st_mtime_ns, st.st_size]


# ---------------------------------------------------------------- the server's side
class Worker:
    def __init__(self):
        self.p: subprocess.Popen | None = None
        self.lock = threading.Lock()   # (one job at a time: two big assemblies at once are what fills a machine)

    def run(self, job: dict, log=lambda s: None) -> dict:
        with self.lock:
            for _ in range(2):   # (a worker that ends by itself just as it is asked has not begun: another is asked)
                res = self._ask(job, log)
                if res is not None:
                    if res.get("error"):
                        raise RuntimeError(res["error"])
                    return res
            raise RuntimeError("the STEP worker does not start")

    def _ask(self, job: dict, log) -> dict | None:
        if self.p is None or self.p.poll() is not None:
            env = dict(os.environ)
            env["PYTHONPATH"] = os.pathsep.join([str(Path(__file__).resolve().parents[1]), env.get("PYTHONPATH", "")])
            self.p = subprocess.Popen([sys.executable, "-u", "-m", "model_crafter.worker"], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace", env=env)
        p, late, tail = self.p, threading.Event(), deque(maxlen=5)
        try:
            p.stdin.write(json.dumps(job) + "\n")
            p.stdin.flush()
        except OSError:
            p.kill()
            p.wait()
            return None
        timer = threading.Timer(TIMEOUT, lambda: (late.set(), p.kill()))
        timer.daemon = True
        timer.start()
        try:
            for line in p.stdout:
                line = re.sub(r"\x1b\[[0-9;]*m", "", line).strip()   # (OpenCascade's coloured messages)
                if line.startswith("RESULT "):
                    return json.loads(line[7:])
                if line and not line.startswith("*") and "Step File" not in line and "Statistic" not in line:
                    tail.append(line[-160:])
                    log(line[-160:])
        finally:
            timer.cancel()
        code = p.wait()
        if code == 0 and not tail:
            return None
        raise RuntimeError(f"stopped after {TIMEOUT / 60:.0f} minutes" if late.is_set() else f"OpenCascade stopped (exit {code}): {' | '.join(tail)}")

    def close(self) -> None:
        p, self.p = self.p, None
        if p is not None and p.poll() is None:
            p.kill()
            p.wait()


WORKER = Worker()


# ---------------------------------------------------------------- the process
def _size() -> float:
    """This process's memory, GB (0 where it cannot be told)."""
    try:
        return int(Path("/proc/self/statm").read_text().split()[1]) * os.sysconf("SC_PAGE_SIZE") / 2**30
    except (OSError, ValueError, AttributeError):
        return 0.0


def _jobs():
    """The lines of stdin; ends with it, or after IDLE seconds without one."""
    import queue

    q: queue.Queue = queue.Queue()

    def read():
        for line in sys.stdin:
            q.put(line)
        os._exit(0)   # (the server is gone: a job half done is of no use to anyone)

    threading.Thread(target=read, daemon=True).start()
    while True:
        try:
            yield json.loads(q.get(timeout=IDLE))
        except queue.Empty:
            return


def main() -> int:
    from model_crafter import assembly_edit as ae
    from model_crafter import step_parts as sp

    held: dict = {}   # {"key": [path, stamp], "doc", "st"}: the file in memory, as it is on the disk; "made" for "key": an edit written, not read
    log = lambda s: print(s, flush=True)   # noqa: E731

    def let_go():
        held.clear()
        ae.close_all()

    def doc_of(step: str):
        key = [step, stamp(step)]
        if held.get("key") != key:
            let_go()   # (the one before first: never two in memory)
            doc, st = ae._doc(step)
            held.update(key=key, doc=doc, st=st)
        return held["doc"], held["st"]

    for job in _jobs():
        try:
            do = job["do"]
            if do == "scan":
                res = sp.scan(Path(job["step"]), Path(job["out"]), log, doc_of)
            elif do == "hold":
                doc_of(job["step"])
                res = {}
            elif do == "take":
                res = ae.take(job["step"], job["out"], job["job"], log, doc_of(job["step"]))
            elif do == "edit":
                d = doc_of(job["step"])
                held.clear()   # (changed by the edit: no longer the file)
                res = ae.edit(job["step"], job["out"], job["job"], log, d)
                held.update(made=[job["out"], stamp(job["out"])], doc=d[0], st=d[1])
                d = None
            elif do == "show":
                if held.get("made") != [job["step"], stamp(job["step"])]:
                    raise RuntimeError("not the edit just made")
                res = sp.scan(Path(job["step"]), Path(job["out"]), log, lambda _s: (held["doc"], held["st"]), unchecked=True)
                let_go()   # (its labels are not the file's: the next edit works on the file)
            else:
                raise RuntimeError(f"unknown job {do}")
            print("\nRESULT " + json.dumps(res), flush=True)
        except Exception as e:  # noqa: BLE001
            let_go()
            print("\nRESULT " + json.dumps({"error": str(e) if isinstance(e, RuntimeError) else f"{type(e).__name__}: {e}"}), flush=True)
        ae.close_all(held.get("doc"))
        if _size() > LARGE:
            return 0
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
