#!/usr/bin/env python3

import itertools
import math
import sys

from menu_state import controls
from scene_files import TABLE_TOP_METRES, moved_parts, part_xml, physics_seconds, places
from simulator_run import STUDIO_STYLE, chosen_scenarios, run_in_turns, simulate
from test_grab import PLAY, WAIT_UNTIL_HELD, WAIT_UNTIL_LET_GO, begin_world, block_xml, state_after

TABLE_TOP_CM = TABLE_TOP_METRES * 100
WAIT_UNTIL_CHECKED = "wait 0.3"
LOOK_FROM_HOME = ["key 1", "wait 0.1", "wait-for gliding 0 5"]
CLICK = ["press-there", "wait 1.4"]
POINT_AT_THE_SKY = ["point-at 20 20 100"]


class ChosenPlace:
    def __init__(self, state: dict):
        words = state["letting_go"].split(":", 3)
        self.looks = words[0] or "none"
        self.place = [float(word) for word in words[1].split()] if len(words) > 1 else None
        self.turn = float(words[2]) if len(words) > 1 else None
        self.why = words[3] if len(words) > 1 else ""

    def __repr__(self): return str(vars(self))


def grab(name: str) -> list:
    return [f"click-on {name}", "wait 0.1", "click-on Grab", WAIT_UNTIL_HELD, "wait 0.3"]


def point_at(place: tuple, state: str) -> list:
    return ["point-at {} {} {}".format(*place), WAIT_UNTIL_CHECKED, f"state {state}"]


def put_at(place: tuple, state: str) -> list:
    return [
        "click-on Let go", *point_at(place, f"{state} pointed"), f"shot {state} pointed",
        "press-there", "wait-for grab carrying 5", f"state {state} carried", f"shot {state} carried",
        WAIT_UNTIL_LET_GO, "wait 0.5", f"state {state}", f"shot {state}",
    ]


def away_from(goal: tuple, place) -> float:
    return math.dist(goal[:2], (place.x * 100, place.y * 100)) * 10


def brings_it_there(check, root, port):
    bin_ = part_xml("bin", "bin", (0.13, 0.11, 0.035), (0.21, 0.13, TABLE_TOP_METRES), material="Wood")
    cup = part_xml("cup", "cup", (0.05, 0.05, 0.06), (0.20, 0.05, TABLE_TOP_METRES))
    ball = part_xml("ball", "ball", (0.03,) * 3, (0.20, -0.07, TABLE_TOP_METRES))
    folder, opened = begin_world(
        root, "there", [block_xml("a", 0.14, -0.11), block_xml("b", 0.24, -0.02, 0.04), ball, cup, bin_],
    )
    goals = {
        "a": ("across the table", (6, 16, TABLE_TOP_CM), "a carried"),
        "ball": ("into the bin", (18.5, 16, TABLE_TOP_CM + 0.3), "ball carried"),
        "cup": ("to another place", (17, -13, TABLE_TOP_CM), "cup carried"),
    }
    run = simulate(folder, port, [
        *opened, *PLAY, "state start",
        *(step for name, (_, goal, _) in goals.items() for step in (*grab(name), *put_at(goal, name))),
        *grab("a"), *put_at((24, -2, TABLE_TOP_CM + 4), "a on b"),
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name, (where, goal, _) in goals.items():
        seen, carried, now = ChosenPlace(run[f"{name} pointed"]), run[f"{name} carried"], places(run[name])[name]
        check(f"{name}: the place is free", seen.looks == "free" and math.dist(seen.place[:2], goal[:2]) < 0.8, seen)
        check(
            f"{name}: the place stays marked while the arm carries it there",
            carried["marked_place"] and math.dist([float(word) for word in carried["marked_place"].split()], seen.place) < 0.05
            and carried["letting_go"] == "" and carried["status"] == f"SO-101 carries {name} there.",
            (carried["marked_place"], carried["status"]),
        )
        check(
            f"{name}: it stands {where}, upright and within 10 mm of the place that was shown",
            away_from(seen.place, now) < 10 and (name == "ball" or now.lean_degrees() < 3),
            (away_from(seen.place, now), now.lean_degrees()),
        )
        check(
            f"{name}: at the end nothing is marked, and it says so",
            (run[name]["marked_place"], run[name]["grab"], run[name]["status"]) == ("", "nothing", f"{name} is put down."),
            (run[name]["marked_place"], run[name]["grab"], run[name]["status"]),
        )
    on, below = places(run["a on b"])["a"], places(run["a on b"])["b"]
    check(
        "a block stands on another",
        away_from((below.x * 100, below.y * 100), on) < 12 and abs(on.z - below.z - 0.035) < 0.002 and on.lean_degrees() < 3,
        (on, below),
    )
    in_order = ["start", *(f"{name}{when}" for name in (*goals, "a on b") for when in (" pointed", " carried", ""))]
    seconds = [physics_seconds(run[state]) for state in in_order]
    check(
        "physics never starts again",
        all(a < b for a, b in itertools.pairwise(seconds)), seconds,
    )
    state_after(check, run)


def says_why_not(check, root, port):
    wall = part_xml("wall", "box", (0.02, 0.10, 0.26), (0.24, 0.10, TABLE_TOP_METRES), anchored=True)
    post = part_xml("post", "box", (0.04, 0.04, 0.06), (0.2, -0.1, TABLE_TOP_METRES), anchored=True)
    left = part_xml("left", "box", (0.04, 0.04, 0.06), (0.1395, 0.102, TABLE_TOP_METRES), anchored=True)
    right = part_xml("right", "box", (0.04, 0.04, 0.06), (0.2005, 0.138, TABLE_TOP_METRES), anchored=True)
    folder, opened = begin_world(root, "red", [block_xml("a", 0.18, 0.0), wall, post, left, right])
    red = {
        "too far": ((34, -18, TABLE_TOP_CM), "That is out of reach for SO-101."),
        "on the arm": ((2, 0, TABLE_TOP_CM), "a does not fit there: SO-101 is in the way."),
        "between two things": ((17, 12, TABLE_TOP_CM), "a does not fit there: right is in the way."),
        "behind the wall": ((29, 10, TABLE_TOP_CM), "SO-101 has no room there: wall is in the way."),
    }
    run = simulate(folder, port, [
        *opened, *PLAY, *grab("a"), "click-on Let go",
        *(
            step for name, (place, _) in red.items()
            for step in (*point_at(place, name), f"shot {name}", *CLICK, f"state {name} clicked")
        ),
        *POINT_AT_THE_SKY, WAIT_UNTIL_CHECKED, "state nowhere",
        *point_at((23, -10, TABLE_TOP_CM), "touching the post"),
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name, (_, words) in red.items():
        seen, clicked = ChosenPlace(run[name]), run[f"{name} clicked"]
        check.equal(f"{name}: it is red", seen.looks, "red")
        check.equal(f"{name}: ... and it says why", (seen.why, run[name]["status"]), (words, words))
        check(
            f"{name}: ... and a click changes nothing",
            clicked["grab"] == "holding" and clicked["letting_go"].startswith("red") and clicked["grab_at_work"] == "0"
            and places(clicked)["a"].distance_to(places(run[name])["a"]) < 0.001,
            (clicked["grab"], clicked["letting_go"]),
        )
    check.equal("with the mouse on nothing no place is shown", run["nowhere"]["letting_go"], "hidden")
    beside = ChosenPlace(run["touching the post"])
    check("pointed at right beside a post, it stands free of it", beside.looks == "free" and 23.7 < beside.place[0] < 24.3, beside)
    state_after(check, run)


def turns_and_ends_by_itself(check, root, port):
    long_block = part_xml("a", "box", (0.03, 0.08, 0.03), (0.18, 0.0, TABLE_TOP_METRES))
    folder, opened = begin_world(root, "turns", [long_block])
    place = (14, -13, TABLE_TOP_CM)
    run = simulate(folder, port, [
        *opened, *PLAY, *grab("a"), "click-on Let go", *point_at(place, "as it is"), "shot as it is",
        "key r", WAIT_UNTIL_CHECKED, "state turned", "shot turned", *CLICK, WAIT_UNTIL_LET_GO, "wait 0.5", "state down",
        *grab("a"), "click-on Let go", *point_at(place, "before moving"), "click-on SO-101", "wait 0.1",
        "slide Shoulder pan 0.62", "wait 1", "state moved",
        "click-on a", "wait 0.1", "click-on Let go", *point_at(place, "before opening"), "click-on SO-101", "wait 0.1",
        "slide Gripper 0.98", "wait 1.5", "state opened",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    before, after = ChosenPlace(run["as it is"]), ChosenPlace(run["turned"])
    apart = lambda a, b: abs((a - b + 90) % 180 - 90)
    check("R turns it by 90 degrees", (before.looks, after.looks) == ("free", "free") and abs(apart(before.turn, after.turn) - 90) < 1, (before, after))
    down = places(run["down"])["a"]
    stands_at = math.degrees(math.atan2(down.rows[1][0], down.rows[0][0]))
    check(
        "... and that is how it is put down",
        apart(stands_at, after.turn) < 5 and away_from(after.place, down) < 10 and down.lean_degrees() < 3, (stands_at, after, down),
    )
    for name, words in (("moved", "a was moved. Press \"Let go\" again to choose a place."), ("opened", "a fell out of the gripper.")):
        state = run[name]
        check(
            f"{name}: choosing ends, nothing of it stays, and it says so",
            (state["letting_go"], state["marked_place"], state["grab_at_work"], state["status"]) == ("", "", "0", words),
            (state["letting_go"], state["marked_place"], state["grab_at_work"], state["status"]),
        )
    state_after(check, run)


GREEN, RED = (20, 16, TABLE_TOP_CM), (34, -18, TABLE_TOP_CM)
PRESS_PLAY_FIRST = "Press Play first."
SLOWLY = ["click-on Speed", "click-on ¼×", "wait 0.1"]


class Moment:
    """What the program should be doing, as a person would say it who watches it."""

    def __init__(self, doing="nothing", is_paused=False, points="nowhere", is_marked=False, is_off=True, says=""):
        self.doing, self.is_paused, self.points, self.is_marked = doing, is_paused, points, is_marked
        self.is_off, self.says = is_off and doing == "nothing", says

    def but(self, **changes): return Moment(**{**vars(self), "says": "", **changes})

    def key(self): return (self.doing, self.is_paused, self.points if self.doing == "choosing" else "", self.is_marked, self.is_off)

    def ways_on(self) -> dict:
        if self.doing == "nothing": return {"grab": self.but(doing="holding", is_paused=False)} if self.is_off else {"reset": self.but(is_off=True)}
        pauses = {"play": self.but(is_paused=False)} if self.is_paused else {"pause": self.but(is_paused=True)}
        always = {
            **pauses, "r": self.but(), "look from the wrist and back": self.but(),
            "reset": self.but(doing="nothing", is_marked=False, is_off=True),
        }
        says_play = self.but(says=PRESS_PLAY_FIRST)
        if self.doing == "holding":
            return {**always, "esc": self.but(), "enter": self.but(), "let go": says_play if self.is_paused else self.but(doing="choosing")}
        if self.doing == "carrying":
            ways = {**always, "esc": self.but(), "enter": self.but(), "stop": self.but(doing="holding", is_marked=False)}
            return ways if self.is_paused else {**ways, "arrive": self.but(doing="nothing", is_marked=False)}
        right_here = says_play if self.is_paused else self.but(doing="carrying")
        ways = {
            **always, "esc": self.but(doing="holding"), "let go": self.but(doing="holding"), "enter": right_here,
            "point at green": self.but(points="green"), "point at red": self.but(points="red"),
            "point nowhere": self.but(points="nowhere"),
        }
        there = says_play if self.is_paused else self.but(doing="carrying", is_marked=True)
        return {**ways, **({"click": there} if self.points == "green" else {"click": self.but()} if self.points == "red" else {})}


STEPS = {
    "grab": [
        "click-on Speed", "click-on 1×", *PLAY, "click-on a", "wait 0.1", "click-on Grab", WAIT_UNTIL_HELD,
        "click-on SO-101", "wait 0.1", "slide Shoulder lift 0.25", "wait 1.5", "click-on a", "wait 0.1", *SLOWLY,
    ],
    "play": ["click-on Play physics"], "pause": ["click-on Pause physics"], "reset": ["click-on Reset", "wait 0.1"],
    "r": ["key r"], "esc": ["key esc", "wait 0.1", "click-on a"], "enter": ["key enter"], "stop": ["click-on Stop grabbing"],
    "let go": ["click-on Let go"], "arrive": ["click-on Speed", "click-on 1×", WAIT_UNTIL_LET_GO], "click": CLICK,
    "look from the wrist and back": [
        "key 5", "wait 0.1", "wait-for gliding 0 5", *LOOK_FROM_HOME,
    ],
    "point nowhere": POINT_AT_THE_SKY,
    "point at green": ["point-at {} {} {}".format(*GREEN)], "point at red": ["point-at {} {} {}".format(*RED)],
}


def orders(length: int, may_begin=lambda _: True) -> list:
    """Every order of so many actions, from every moment they can begin in."""
    reached, ahead, all_orders = {}, [Moment()], {}
    while ahead:
        now = ahead.pop()
        if now.key() in reached: continue
        reached[now.key()] = now
        ahead += now.ways_on().values()

    def go_on(begin, now, actions):
        if len(actions) == length:
            all_orders[(begin.key(), *actions)] = None
            return
        for action, after in now.ways_on().items(): go_on(begin, after, (*actions, action))

    for begin in reached.values():
        if may_begin(begin): go_on(begin, begin, ())
    return list(all_orders)


def shortest_way(begin: Moment, is_there) -> list:
    ahead, seen = [(begin, [])], set()
    while ahead:
        now, actions = ahead.pop(0)
        if is_there(now): return actions
        if now.key() in seen: continue
        seen.add(now.key())
        ahead += [(after, [*actions, action]) for action, after in now.ways_on().items()]
    raise LookupError("no way there")


def walk_through(wanted: list) -> list:
    now, left, walk = Moment(), dict.fromkeys(wanted), []

    def do(action):
        nonlocal now
        now = now.ways_on()[action]
        walk.append((action, now))

    while left:
        begins = {order[0] for order in left}
        for action in shortest_way(now, lambda moment: moment.key() in begins): do(action)
        order = next(order for order in left if order[0] == now.key())
        for action in order[1:]: do(action)
        done = [(before.key(), *(action for action, _ in walk[i:i + len(order) - 1]))
                for i, before in enumerate([Moment(), *(after for _, after in walk)])]
        for each in done: left.pop(each, None)
    return walk


def follows(check, root, port, name: str, wanted: list, timeout=120):
    folder, opened = begin_world(root, name, [block_xml("a", 0.15, -0.14)])
    walk = walk_through(wanted)
    run = simulate(folder, port, [
        *opened, *LOOK_FROM_HOME,
        *(step for n, (action, _) in enumerate(walk) for step in (*STEPS[action], "wait 0.12", f"state {n}")),
        "quit",
    ], STUDIO_STYLE, timeout=timeout)
    check.ran_clean(run)
    wrong, before = [], None
    for n, (action, should) in enumerate(walk):
        if str(n) not in run.states: break
        state = run[str(n)]
        chosen, is_playing = ChosenPlace(state), not should.is_paused
        looks = {"green": "free", "red": "red", "nowhere": "hidden"}[should.points] if should.doing == "choosing" else "none"
        saw = {
            "doing": "carrying" if state["grab_at_work"] == "1" else "choosing" if state["letting_go"] else state["grab"],
            "looks": chosen.looks.removeprefix("looks_"), "is_marked": bool(state["marked_place"]),
            "physics": state["physics"], "says": state["status"] if should.says else "",
            "goes back": action != "reset" and before is not None and physics_seconds(state) < physics_seconds(before),
        }
        expected = {
            "doing": {"holding": "holding", "nothing": "nothing"}.get(should.doing, should.doing), "looks": looks, "is_marked": should.is_marked,
            "physics": "off" if should.is_off else "playing" if is_playing else "paused", "says": should.says, "goes back": False,
        }
        if saw != expected:
            wrong.append(([each for each, _ in walk[max(0, n - 3):n + 1]], {key: (saw[key], expected[key]) for key in saw if saw[key] != expected[key]}))
        before = state
    check(f"{name}: after each of {len(walk)} actions it does what it should", not wrong, wrong[:4])
    state_after(check, run)


def every_action_while(doing: str, is_paused: bool):
    def scenario(check, root, port):
        follows(check, root, port, scenario.__name__, orders(1, lambda moment: (moment.doing, moment.is_paused) == (doing, is_paused)))

    scenario.__name__ = f"every_action_while_{doing}{'_paused' if is_paused else ''}"
    return scenario


SCENARIOS = [
    brings_it_there, says_why_not, turns_and_ends_by_itself,
    *(every_action_while(doing, is_paused) for doing in ("holding", "choosing", "carrying") for is_paused in (False, True)),
]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "letting-go"))
