import concurrent.futures
import importlib
import json
import os
import pathlib
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import _winapi

PORTS_EACH = 20
PICTURES, SPEED, TRACING, FILMS = "pictures", "speed", "tracing", "films"
STATE_LINES = {
    "fps": SPEED, "latency_ms": SPEED, "samples_per_second": SPEED, "video_pictures": FILMS,
}
STEPS = {"video": FILMS, "film": FILMS}
needs_a_mac = set()


def noting(need, usual):
    def noted(*args, **kwargs):
        needs_a_mac.add(need)
        return usual(*args, **kwargs)
    return noted


class WatchedState(dict):
    def __getitem__(self, line):
        if line in STATE_LINES: needs_a_mac.add(STATE_LINES[line])
        if line.startswith("trace"): needs_a_mac.add(TRACING)
        return super().__getitem__(line)

    def get(self, line, default=None):
        return self[line] if line in self else default


class FolderAsDisk:
    def __init__(self, folder: pathlib.Path):
        self.place = folder / "disk"

    def __enter__(self):
        self.place.mkdir(parents=True)
        shutil.rmtree(self.trash(), ignore_errors=True)
        return self

    def __exit__(self, *_): pass

    def trash(self) -> pathlib.Path: return pathlib.Path(os.environ["SO101_TRASH"])

    def in_trash(self) -> list[str]:
        return sorted(path.name for path in self.trash().iterdir()) if self.trash().exists() else []


def write_paths_the_mac_way() -> None:
    usual = pathlib.WindowsPath.__str__
    pathlib.WindowsPath.__str__ = lambda path: usual(path) if path.drive else usual(path).replace("\\", "/")


def close_folders_the_mac_way() -> None:
    usual = os.chmod

    def chmod(path, mode, **how):
        if not os.path.isdir(path): return usual(path, mode, **how)
        user = os.environ["USERNAME"]
        rights = ["/remove:d", user] if mode & 0o200 else ["/deny", f"{user}:(WD,AD,DC)"]
        subprocess.run(["icacls", str(path), *rights], check=True, capture_output=True)

    os.chmod = chmod


def link_folders_the_mac_way() -> None:
    usual = os.symlink

    # Windows lets only an administrator make a symbolic link, but anyone a junction.
    def symlink(target, link, *args, **how):
        if os.path.isdir(target): _winapi.CreateJunction(os.path.abspath(target), os.fspath(link))
        else: usual(target, link, *args, **how)

    os.symlink = symlink


def ports_of_its_own():
    first = int(os.environ["SO101_FIRST_PORT"])
    for port in range(first, first + PORTS_EACH):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            try: sock.bind(("127.0.0.1", port))
            except OSError: continue
        yield port


def watch(simulator_run, pictures) -> None:
    pictures.png_pixels = noting(PICTURES, pictures.png_pixels)
    pictures.png_size = noting(PICTURES, pictures.png_size)
    simulator_run.TemporaryDisk = FolderAsDisk
    # Asked for any free port, Windows gives two scenarios the same one.
    ports = ports_of_its_own()
    simulator_run.free_port = lambda: next(ports)

    class WatchedRun(simulator_run.Run):
        def __init__(self, *args):
            super().__init__(*args)
            self.states = {name: WatchedState(state) for name, state in self.states.items()}

    simulator_run.Run = WatchedRun
    usual = simulator_run.simulate

    def simulate(folder, port, steps, args=(), *more, **how):
        options = [str(option) for option in args]
        if "--frame-log" in options: needs_a_mac.add(SPEED)
        # The simulator looks for the last / to find the folder of the robot's file.
        options = [option.replace("\\", "/") if before == "--urdf" else option for before, option in zip(["", *options], options)]
        for step in steps:
            verb, _, rest = step.partition(" ")
            if verb == "wait-for" and rest.startswith("traced"): needs_a_mac.add(TRACING)
            if verb in STEPS: needs_a_mac.add(STEPS[verb])
        return usual(folder, port, steps, options, *more, **how)

    simulator_run.simulate = simulate


def scenarios_in(module, lists: str) -> list:
    listed = getattr(module, lists, ())
    return [one for entry in listed for one in (entry if isinstance(entry, (list, tuple)) else [entry])]


def list_scenarios(folder: str, suites: list[str]) -> int:
    sys.path.insert(0, folder)
    sys.argv = ["list"]
    found = {}
    for suite in suites:
        try: module = importlib.import_module(suite)
        except BaseException: continue
        found[suite] = {each: [s.__name__ for s in scenarios_in(module, each)] for each in ("SCENARIOS", "ALONE")}
    print(json.dumps(found))
    return 0


def main() -> int:
    if sys.argv[1] == "--list": return list_scenarios(sys.argv[2], sys.argv[3:])
    folder, suite, name, report = sys.argv[1:]
    sys.path.insert(0, folder)
    sys.argv = [suite]
    write_paths_the_mac_way()
    close_folders_the_mac_way()
    link_folders_the_mac_way()
    import pictures
    import simulator_run
    watch(simulator_run, pictures)
    scenario = next(s for s in scenarios_in(importlib.import_module(suite), "SCENARIOS") if s.__name__ == name)
    root = pathlib.Path(tempfile.mkdtemp(prefix=f"so101-{suite}-{name}-"))
    began = time.perf_counter()
    # As on the Mac, where up to four run at a time. Only the main thread may say what Ctrl-C does.
    with concurrent.futures.ThreadPoolExecutor(1) as pool: checks = pool.submit(simulator_run.run_scenario, scenario, root).result()
    took = time.perf_counter() - began
    failed = simulator_run.print_results(checks)
    if not failed: shutil.rmtree(root, ignore_errors=True)
    pathlib.Path(report).write_text(json.dumps({
        "seconds": took, "needs_a_mac": sorted(needs_a_mac), "folder": str(root) if failed else "", "checks": checks.results,
    }), encoding="utf8")
    return failed != 0


if __name__ == "__main__":
    sys.exit(main())
