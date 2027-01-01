import math
import subprocess
import time

from camera import VIEWS_LOOK_AT, check_looks_from, degrees
from menu_state import difference, largest_difference, number, numbers
from menu_steps import WAIT_FOR_ARM_SCRIPT, WAIT_FOR_CAMERA
from pictures import png_pixels, png_size
from simulator_run import (
    ELBOW, LIFT, REST_POSE, SIMULATOR, STREAMER, STUDIO_STYLE, make_folder, rest_of_pretend_servos, simulate, streaming,
    wave_samples, write_recording,
)


def played_from_command_line(check, root, port):
    folder = make_folder(root, "played", {"wave": wave_samples(20)})
    whole = 20 - 1 / 120
    log = folder / "frames.csv"
    run = simulate(folder, port, [
        WAIT_FOR_ARM_SCRIPT, "state begun",
        "wait 1.6", "state playing",
        "wait 0.8", "state later",
        "key space", "wait 0.6", "state paused",
        "wait 0.6", "state still_paused",
        "seek 0.5", "wait 0.4", "state sought_paused",
        "click-on Play physics", "wait 0.6", "state resumed",
        "seek 0.9", "wait 0.4", "state sought",
        "seek 0.97", "wait 1.6", "state ended",
        "quit",
    ], STUDIO_STYLE + ["--play", "wave", "--frame-log", log])
    check.ran_clean(run)
    playing = run["playing"]
    check(
        "the message box and the chip say so",
        playing["pinned"] == "Playing wave on screen only." and playing["following"] == "Playing wave",
        (playing["pinned"], playing["following"]),
    )
    check(
        "samples arrive at the recorded rate",
        100 < number(run["later"], "samples_per_second") < 135,
        run["later"]["samples_per_second"],
    )
    check(
        "none are lost",
        playing["samples_lost"] == "0" and playing["samples_malformed"] == "0",
        playing["samples_lost"],
    )
    paused, still = run["paused"], run["still_paused"]
    check(
        "Space pauses",
        (
            paused["play_paused"] == "1"
            and paused["pinned"] == "Paused wave on screen only."
            and paused["following"] == "Paused wave"
        ),
        (paused["play_paused"], paused["pinned"]),
    )
    check(
        "paused, it stays where it is, and no samples arrive",
        (paused["play_at"], paused["samples_received"]) == (still["play_at"], still["samples_received"]),
        (paused["play_at"], still["play_at"]),
    )
    sought = run["sought_paused"]
    check.near("dragging the bar while paused moves to that place", number(sought, "play_at"), 0.5 * whole, 0.15)
    check(
        "... and shows that pose, with one sample",
        int(sought["samples_received"]) == int(still["samples_received"]) + 1,
        (still["samples_received"], sought["samples_received"]),
    )
    check(
        "Play carries on from there",
        (
            run["resumed"]["play_paused"] == "0"
            and 0.2 < difference(sought, run["resumed"], "play_at") < difference(sought, run["resumed"]) + 0.05
        ),
        run["resumed"]["play_at"],
    )
    check(
        "dragging the bar while playing jumps there",
        0.05 < number(run["sought"], "play_at") - 0.9 * whole < difference(run["resumed"], run["sought"]) + 0.05,
        run["sought"]["play_at"],
    )
    ended = run["ended"]
    check(
        "it ends by itself, saying so",
        (
            ended["source"] == "None"
            and ended["status"] == "Finished wave. The arm is back at rest."
            and ended["status_is_warning"] == "0"
        ),
        (ended["source"], ended["status"]),
    )
    check(
        "... with the arm on screen back where the recording began, at rest",
        largest_difference(numbers(ended, "last_sample"), rest_of_pretend_servos()) < 0.01,
        ended["last_sample"],
    )
    frames = [line.split(",") for line in log.read_text().splitlines()[1:]]
    drawn_samples = [(int(row[3]), float(row[4])) for row in frames if row[3]]
    check("the frame log names the sample each frame drew", len(drawn_samples) > 200, len(drawn_samples))
    if not drawn_samples: return
    ages = sorted(age for _, age in drawn_samples)
    check(
        "... and its age, a few milliseconds",
        ages[0] >= 0 and ages[len(ages) // 2] < 20 and ages[len(ages) * 49 // 50] < 60 and ages[-1] < 500,
        (ages[0], ages[len(ages) // 2], ages[len(ages) * 49 // 50], ages[-1]),
    )
    check("the age of samples is summed up on exit", "Sample age when a frame picked it up" in run.out, run.out[-300:])


AT_ONCE = "wait-for arm_script_sends 1 1.5"


def command_line(check, root, port):
    folder = make_folder(root, "options", {"wave": wave_samples(20)})
    run = simulate(folder, port, [AT_ONCE, "wait 1.5", "state s", "quit"], ["--play", "wave"])
    check.ran_clean(run)
    check(
        "--play NAME starts playing it at once",
        (run["s"]["source"], run["s"]["playing"]) == ("Recording", "wave") and number(run["s"], "play_at") > 0.5,
        (run["s"]["source"], run["s"]["play_at"]),
    )
    run = simulate(folder, port, [AT_ONCE, "wait 2.4", "state s", "quit"], ["--live"])
    check.ran_clean(run)
    check(
        "--live starts following the arm at once",
        run["s"]["source"] == "Live" and number(run["s"], "samples_per_second") > 90,
        (run["s"]["source"], run["s"]["samples_per_second"]),
    )

    run = simulate(folder, port, [
        "wait 0.3", "state s",
        "key 3", WAIT_FOR_CAMERA, "key p", "wait 0.4", "state side",
        "wheel 300 300 1", "wait 0.3", "key 2", WAIT_FOR_CAMERA, "state front",
        "key esc", "wait 0.5", "state escaped",
        "quit",
    ], ["--pose", 10, -20, 30, 40, 50, 0.5])
    check(
        "--pose holds that pose, and Esc does not close it",
        run.code == 0 and "escaped" in run.states,
        f"exit {run.code}: {run.err[-200:]}",
    )
    wanted = [math.radians(v) for v in (10, -20, 30, 40, 50)] + [0.5]
    check(
        "... the pose given, in degrees",
        largest_difference(numbers(run["s"], "last_sample"), wanted) < 1e-9,
        run["s"]["last_sample"],
    )
    check.equal("... with no menu", run["s"]["controls"], "")
    check_looks_from(check, run["side"], "side", "... the view keys still working")
    check_looks_from(
        check,
        run["front"],
        "front",
        "... also after a turn of the wheel, which has nothing to scroll there",
    )
    shots = list((folder / "shots").glob("*.png"))
    width, height = (int(v) for v in run["s"]["window"].split())
    size = png_size(shots[0]) if len(shots) == 1 else (0, 0)
    check(
        "... and P saving the view, which is then the whole window",
        size[0] >= width and size[0] * height == size[1] * width,
        [png_size(p) for p in shots],
    )

    run = simulate(folder, port, ["state s", "quit"], STUDIO_STYLE + ["--view", 30, 20])
    a, e = math.radians(30), math.radians(20)
    eye = [
        VIEWS_LOOK_AT[0] + math.cos(e) * math.cos(a),
        VIEWS_LOOK_AT[1] + math.cos(e) * math.sin(a),
        VIEWS_LOOK_AT[2] + math.sin(e),
    ]
    check(
        "--view puts the camera that far round and above",
        largest_difference(numbers(run["s"], "eye"), eye) < 1e-9,
        run["s"]["eye"],
    )
    run = simulate(folder, port, [
        "state s",
        "key 2", WAIT_FOR_CAMERA, "key 1", WAIT_FOR_CAMERA, "state reset",
        "quit",
    ], STUDIO_STYLE + ["--camera", 1, 0, 0.5, 0, 0, 0.1, 45])
    check("--camera puts it exactly", numbers(run["s"], "eye") == [1, 0, 0.5], run["s"]["eye"])
    check(
        "... looking at the point given",
        (
            abs(abs(number(run["s"], "heading_deg")) - 180) < 1e-6
            and abs(number(run["s"], "pitch_deg") + degrees(math.atan2(0.4, 1))) < 1e-6
        ),
        (run["s"]["heading_deg"], run["s"]["pitch_deg"]),
    )
    check(
        "... and R comes back to it",
        run["reset"]["eye"] == run["s"]["eye"] and run["reset"]["pitch_deg"] == run["s"]["pitch_deg"],
        run["reset"]["eye"],
    )

    picture = folder / "one.png"
    run = simulate(folder, port, ["key 2", "state s"], ["--size", 640, 400, "--after", 1.0, "--screenshot", picture])
    size = png_size(picture) if picture.exists() else (0, 0)
    check(
        "--screenshot saves a picture of the window and quits",
        run.code == 0 and size[0] >= 640 and size[0] % 640 == 0 and size[0] * 400 == size[1] * 640,
        f"exit {run.code}, {size}",
    )
    check(
        "... after waiting as long as --after says",
        run.out.count("Saved") == 1 and float(run.out.split(" frames in ")[1].split(" s")[0]) >= 1.0,
        run.out[-200:],
    )
    check_looks_from(
        check,
        run["s"],
        "front",
        "... with nobody to see the camera glide, a view's key puts it there at once",
    )

    def middle(name, *more):
        path = folder / f"{name}.png"
        simulate(folder, port, [], STUDIO_STYLE + ["--hide-menu", "--size", 640, 400, "--screenshot", path, *more])
        width, height, rows = png_pixels(path)
        return b"".join(row[3 * (width // 5):3 * (width * 4 // 5)] for row in rows[height // 5:height * 4 // 5])

    apart = lambda a, b: sum(abs(x - y) for x, y in zip(a[::7], b[::7])) / len(a[::7])
    nothing = middle("nothing")
    stretched_out = [0.5, 0.0, 0.0, 1.0, 0.0, 0.5]
    with streaming(port, stretched_out):
        at_once, later = middle("streamed"), middle("streamed_later", "--after", 0.8)
    check(
        "--screenshot with samples arriving is of the pose they give, not of the arm before the first",
        apart(at_once, nothing) > 2,
        f"{apart(at_once, nothing):.2f} levels apart on average",
    )
    check(
        "... the same as after a while",
        apart(at_once, later) < 0.5,
        f"{apart(at_once, later):.2f} levels apart on average",
    )

    run = simulate(folder, port, ["wait 0.5", "close"], STUDIO_STYLE)
    check("closing the window quits", run.code == 0, f"exit {run.code}")
    check(
        "the rates are printed on the way out",
        "Drew " in run.out and "Received 0 samples" in run.out,
        run.out[-200:],
    )

    first = subprocess.Popen([
        str(SIMULATOR),
        "--port",
        str(port),
        "--streamer",
        str(folder / "streamer"),
        "--do",
        "wait 2.5; quit",
    ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)
    second = simulate(folder, port, ["quit"])
    first.wait(timeout=30)
    check(
        "a second simulator on the same port refuses to start",
        second.code == 1 and "Is another simulator" in second.err,
        f"exit {second.code}: {second.err.strip()[-120:]}",
    )

    done = subprocess.run([str(SIMULATOR), "--no-such-option"], capture_output=True, text=True)
    check(
        "an option it does not know prints how to use it, as an error",
        done.returncode == 2 and done.stderr.startswith("Usage: simulator"),
        f"exit {done.returncode}",
    )
    done = subprocess.run([str(SIMULATOR), "--help"], capture_output=True, text=True)
    check(
        "--help prints the same on standard output",
        (
            done.stdout.startswith("Usage: simulator")
            and "--do" in done.stdout
            and "--check-table" in done.stdout
            and "--check-self" in done.stdout
        ),
        done.stdout[:40],
    )
    done = subprocess.run([str(SIMULATOR), "--urdf", str(folder / "none.urdf")], capture_output=True, text=True)
    check(
        "a robot description that is not there is an error",
        done.returncode == 1 and done.stderr.strip(),
        f"exit {done.returncode}: {done.stderr.strip()[:80]}",
    )
    bad_map = folder / "map.txt"
    bad_map.write_text("shoulder_pan 1 0\n")
    done = subprocess.run([str(SIMULATOR), "--joint-map", str(bad_map)], capture_output=True, text=True)
    check(
        "a joint map that misses a joint is an error",
        done.returncode == 1 and done.stderr.strip(),
        f"exit {done.returncode}: {done.stderr.strip()[:80]}",
    )
    run = simulate(folder, port, ["wait 0.3", "click-on No such button", "wait 0.3", "quit"])
    check(
        "a step that names nothing on screen fails the run",
        run.code == 3 and 'nothing on screen is labelled "No such button"' in run.err,
        f"exit {run.code}",
    )
    run = simulate(folder, port, ["dance", "quit"])
    check(
        "a step it does not know fails the run",
        run.code == 3 and 'could not do "dance' in run.err,
        f"exit {run.code}",
    )


def tools(check, root, port):
    import tap_table

    folder = make_folder(root, "tools", {"wave": wave_samples(4)})
    demo = STREAMER / "recordings" / "demo.txt"
    if demo.exists():
        done = subprocess.run([str(SIMULATOR), "--check-table", "demo"], capture_output=True, text=True)
        check(
            "--check-table finds the demonstration clear of the table",
            done.returncode == 0 and "stays clear of the table in all" in done.stdout,
            done.stdout.strip().split(": ")[-1],
        )
    through = folder / "through.txt"
    samples = []
    for n in range(240):
        pose = list(REST_POSE)
        pose[LIFT] = REST_POSE[LIFT] + math.radians(60) * n / 239
        samples.append((1000 + n / 120, pose))
    write_recording(through, samples)
    done = subprocess.run([str(SIMULATOR), "--check-table", str(through)], capture_output=True, text=True)
    said = done.stdout.strip().split(": ")[-1]
    check(
        "--check-table finds one that goes through it",
        done.returncode == 1 and "is in the table in" in said and "deepest" in said,
        said,
    )
    deepest = float(said.split("deepest ")[1].split(" mm")[0])
    check("... and by a believable amount", 5 < deepest < 300, f"{deepest} mm")
    zeros, far_off = (tap_table.Zeros(tap_table.REFERENCE_CALIBRATION, tap_table.JOINT_MAP, unsure) for unsure in (tap_table.UNSURE, (3, 3, 5)))
    for name, question, refused in (
        ("the way on which tap_table.py taps the table is free",
         lambda: tap_table.check_the_way(zeros, tap_table.rest_pose(zeros.calibration), tap_table.SPOTS + tap_table.CHECK_SPOTS, SIMULATOR), ""),
        ("... and it does not begin close to its base, where zeros that are far off make it touch itself",
         lambda: tap_table.check_the_way(far_off, tap_table.rest_pose(zeros.calibration), [tap_table.CHECK_SPOTS[0]], SIMULATOR), "is in itself in"),
        ("... and it does not go a way through the table",
         lambda: tap_table.ask_simulator(SIMULATOR, zeros, "--check-table", [pose for _, pose in samples]), "is in the table in"),
    ):
        try:
            question()
            said = ""
        except tap_table.TapsFailed as error:
            said = str(error)
        check(name, refused in said if refused else said == "", said[-80:])
    one_pose = folder / "one pose.txt"
    for spot in (*tap_table.SPOTS[::3], *tap_table.CHECK_SPOTS, tap_table.Spot(0, 200, 20, 90)):
        pose = zeros.ticks_of(zeros.way_down(spot, tap_table.np.array([10]))[0])
        write_recording(one_pose, [(1000, tap_table.to_angles(pose, zeros.calibration))] * 2)
        done = subprocess.run([str(SIMULATOR), "--check-table", str(one_pose)], capture_output=True, text=True)
        height = zeros.heights(pose)[0]
        nearest = float(done.stdout.split("nearest ")[1].split(" mm")[0])
        check(f"tap_table.py puts the gripper as high as the simulator does, at {spot}", abs(nearest - height) < 0.3, f"{height:.1f} and {nearest} mm")
    done = subprocess.run([str(SIMULATOR), "--check-table", "no such recording"], capture_output=True, text=True)
    check(
        "--check-table on a recording that is not there is an error",
        done.returncode == 1 and "No recording at" in done.stderr,
        done.stderr.strip()[:80],
    )
    empty = folder / "empty.txt"
    empty.write_text("# so101-angles v1\n")
    done = subprocess.run([str(SIMULATOR), "--check-table", str(empty)], capture_output=True, text=True)
    check(
        "... and so is one with no samples",
        done.returncode == 1 and "has no samples" in done.stderr,
        done.stderr.strip()[-40:],
    )

    if demo.exists():
        done = subprocess.run([str(SIMULATOR), "--check-self", "demo"], capture_output=True, text=True)
        check(
            "--check-self finds the demonstration clear of itself",
            done.returncode == 0 and "stays clear of itself in all" in done.stdout,
            done.stdout.strip().split(": ")[-1],
        )
    folding = folder / "folding.txt"
    opened = list(REST_POSE)
    opened[LIFT], opened[ELBOW] = math.radians(-9.5), math.radians(-48.7)
    samples = [(1000 + n / 120, [a + (b - a) * n / 239 for a, b in zip(REST_POSE, opened)]) for n in range(240)]
    for n in range(240):
        pose = list(opened)
        pose[ELBOW] = opened[ELBOW] + (math.radians(97) - opened[ELBOW]) * n / 239
        samples.append((1002 + n / 120, pose))
    write_recording(folding, samples)
    done = subprocess.run([str(SIMULATOR), "--check-self", str(folding)], capture_output=True, text=True)
    said = done.stdout.strip().split(": ")[-1]
    check(
        "--check-self finds one that goes into itself",
        done.returncode == 1 and "is in itself in" in said and "deepest" in said,
        said,
    )
    check("... and says which two parts", "base_link" in said and "gripper_link" in said, said)
    deepest = float(said.split("deepest ")[1].split(" mm")[0])
    check("... and by a believable amount", 3 < deepest < 40, f"{deepest} mm")
    done = subprocess.run([str(SIMULATOR), "--check-table", str(folding)], capture_output=True, text=True)
    check(
        "... though it never touches the table",
        done.returncode == 0 and "stays clear of the table" in done.stdout,
        done.stdout.strip().split(": ")[-1],
    )
    done = subprocess.run([str(SIMULATOR), "--check-self", "no such recording"], capture_output=True, text=True)
    check(
        "--check-self on a recording that is not there is an error",
        done.returncode == 1 and "No recording at" in done.stderr,
        done.stderr.strip()[:80],
    )

    done = subprocess.run([str(SIMULATOR), "--check-ik", "400"], capture_output=True, text=True)
    check("--check-ik passes its own bar", done.returncode == 0, done.stdout.strip()[-200:])
    followed = float(done.stdout.split("all the way in ")[1].split("(")[1].split("%")[0])
    anywhere = float(done.stdout.split("and in ")[1].split("(")[1].split("%")[0])
    check("the solver follows a moving target in at least nine cases in ten", followed >= 90, f"{followed}%")
    check(
        "... and reaches a far-off one nearly always once other starting shapes are tried",
        anywhere >= 98,
        f"{anywhere}%",
    )
    check("... never leaving a joint outside its limits", "No joint ever left its limits." in done.stdout, "")
    again = subprocess.run([str(SIMULATOR), "--check-ik", "400"], capture_output=True, text=True)
    check("the check gives the same answer every time", again.stdout == done.stdout, "")

    done = subprocess.run(
        [str(SIMULATOR), "--dump-fk", "--pose", "0", "0", "0", "0", "0", "0"],
        capture_output=True,
        text=True,
    )
    lines = done.stdout.strip().split("\n")
    check(
        "--dump-fk prints a name and a 4 by 4 matrix for each of the eight links",
        done.returncode == 0 and len(lines) == 8 * 5,
        len(lines),
    )
    check(
        "... with the base at the origin",
        lines[0] == "base_link" and [float(v) for v in lines[1].split()] == [1, 0, 0, 0],
        lines[:2],
    )
