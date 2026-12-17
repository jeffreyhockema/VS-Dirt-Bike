"""Screenshot session for VS Cycle: a test server and an off-screen game client, driven step by step.

    python tools/shots/session.py [--seed 1234] [--playstyle surviveandbuild] [--zip bin/Release/dirtbike_<version>.zip] [--vd 320]

It reuses the VS Backrooms client rig (..\\VS Backrooms\\tools\\clientrig\\rig.py: the shared client lock, the isolated
client data dir with a copy of your clientsettings.json, the window moved off-screen once the world has loaded) with
this repo's ShotBot fork (tools/shots/shotbot: adds `holdbg`, `orbit` and `mount`, and the server command /shot to
place vehicles, seat bot riders on them and drive them). The world is a fresh creative standard world.

Once the client is in the world, append steps to <root>/in.txt, one per line, as in a rig scenario:
    bot: <shotbot line>      e.g. bot: tp 100 120 -40   bot: holdbg 3000 walkforward sprint   bot: mega hero
    cmd: <chat line>         a command from the player, waiting for its reply
    server: <console line>   a server console command
    sleep: <ms>
    quit                     close the client and the server
Results go to <root>/out.txt; shots are <root>/run/bot/<name>.png. <root> is %LOCALAPPDATA%\\vscycle-shots.
The copied clientsettings.json (it holds your login session) is deleted when the session ends.
"""
import argparse
import glob
import json
import os
import shutil
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
os.environ.setdefault("VINTAGE_STORY", r"G:\Games\Vintagestory")
ROOT = os.path.join(os.environ.get("LOCALAPPDATA", os.path.expanduser("~")), "vscycle-shots")
os.environ["BACKROOMS_RIG_ROOT"] = ROOT
RIG = os.path.abspath(os.path.join(REPO, "..", "VS Backrooms", "tools", "clientrig"))
sys.path.insert(0, RIG)
import rig  # noqa: E402

SHOTBOT_OUT = os.path.join(HERE, "shotbot", "out", "Mods", "shotbot")
CLIENT_CFG = {"CameraFreeLookReturn": 60}
VD = 320
ZIP = None


def prepare_mods(mods, root):
    """Client and server mods: the dirtbike zip and the ShotBot fork (its server half adds the /shot staging commands)."""
    os.makedirs(mods, exist_ok=True)
    for old in glob.glob(os.path.join(mods, "dirtbike_*.zip")):
        os.remove(old)
    shutil.copy(ZIP, mods)
    shutil.rmtree(os.path.join(mods, "shotbot"), ignore_errors=True)
    shutil.copytree(SHOTBOT_OUT, os.path.join(mods, "shotbot"))
    smods = os.path.join(root, "servermods")
    shutil.rmtree(smods, ignore_errors=True)
    os.makedirs(smods)
    shutil.copy(ZIP, smods)
    shutil.copytree(SHOTBOT_OUT, os.path.join(smods, "shotbot"))
    return smods


_prepare_client_data = rig.prepare_client_data


def prepare_client_data(data):
    _prepare_client_data(data)
    p = os.path.join(data, "clientsettings.json")
    with open(p, encoding="utf-8") as f:
        s = json.load(f)
    s["intSettings"]["viewDistance"] = VD
    with open(p, "w", encoding="utf-8") as f:
        json.dump(s, f, indent=2)
    os.makedirs(os.path.join(data, "ModConfig"), exist_ok=True)
    with open(os.path.join(data, "ModConfig", "dirtbike-client.json"), "w", encoding="utf-8") as f:
        json.dump(CLIENT_CFG, f, indent=2)


def running_clients():
    """Clients of this game install only. The client is single-instance per install: other sessions' rigs run clients
    from their own copies of the game (e.g. G:\\Games\\realworld-vs-lane2) and do not take ours over, nor we theirs."""
    import subprocess
    exe = os.path.normcase(os.path.abspath(rig.CLIENT))
    ps = ("Get-CimInstance Win32_Process -Filter \"Name='Vintagestory.exe'\" | "
          "ForEach-Object { \"$($_.ProcessId)|$($_.ExecutablePath)\" }")
    try:
        out = subprocess.run(["powershell", "-NoProfile", "-Command", ps], capture_output=True, text=True, timeout=60).stdout
    except (OSError, subprocess.SubprocessError):
        return rig.running_clients_all()
    pids = []
    for line in out.splitlines():
        pid, _, path = line.strip().partition("|")
        if path and os.path.normcase(os.path.abspath(path)) == exe:
            pids.append(pid)
    return pids


rig.running_clients_all = rig.running_clients
rig.running_clients = running_clients
rig.prepare_mods = prepare_mods
rig.prepare_client_data = prepare_client_data


def main():
    global VD, ZIP
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", default="20261216")
    ap.add_argument("--port", type=int, default=42997)
    ap.add_argument("--vd", type=int, default=VD)
    ap.add_argument("--zip", default=None)
    ap.add_argument("--playstyle", default="creativebuilding", help="e.g. surviveandbuild (then /gamemode creative)")
    a = ap.parse_args()
    VD = a.vd
    ZIP = os.path.abspath(a.zip) if a.zip else sorted(glob.glob(os.path.join(REPO, "bin", "Release", "dirtbike_*.zip")), key=os.path.getmtime)[-1]
    a.mods = os.path.join(ROOT, "clientmods")
    a.world = {"worldType": "standard", "playStyle": a.playstyle}
    inp, outp = os.path.join(ROOT, "in.txt"), os.path.join(ROOT, "out.txt")
    os.makedirs(ROOT, exist_ok=True)
    for f in (inp, outp):
        open(f, "w").close()
    rig.log("mod zip " + ZIP)
    run = rig.Run(a)

    def out(line):
        with open(outp, "a", encoding="utf-8") as f:
            f.write(line + "\n")

    try:
        run.start()
        out("READY player " + str(run.player))
        pos, n = 0, 0
        while True:
            with open(inp, encoding="utf-8") as f:
                f.seek(pos)
                chunk = f.read()
            lines = chunk.split("\n")
            if not chunk.endswith("\n"):
                lines, rest = lines[:-1], lines[-1]
            else:
                rest = ""
            pos += len(chunk.encode("utf-8")) - len(rest.encode("utf-8"))
            quit_ = False
            for line in lines:
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                if line == "quit":
                    quit_ = True
                    break
                n += 1
                kind, _, text = line.partition(":")
                run.run_step(n, {kind.strip(): text.strip()})
                st = run.steps[-1]
                out(f"{n} {'ok' if st['ok'] else 'FAIL'} {kind.strip()}: {text.strip()} | {st['detail']}")
            if quit_ or (run.client and run.client.poll() is not None):
                out("QUIT" if quit_ else "CLIENT EXITED " + str(run.crash))
                break
            time.sleep(0.3)
    except Exception as e:  # noqa: BLE001
        out("FAILED " + repr(e))
        rig.log("FAILED " + repr(e))
    finally:
        run.finish(False)
        try:
            os.remove(os.path.join(run.cdata, "clientsettings.json"))
        except OSError:
            pass
        out("DONE")


if __name__ == "__main__":
    main()
