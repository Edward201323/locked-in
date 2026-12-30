STYLES = "Traced|Studio"
LIGHTS = "Studio|Daylight|Desk lamp"
GRID = "10 cm grid (G)"
SERVOS = "Shoulder pan|Shoulder lift|Elbow|Wrist flex|Wrist roll|Gripper"
RECORDING_GIVEN = "Hold still|Sliders|Recording|RECORDINGS|Loop|Grab a thing|Back to rest|Wrist view (5)"
REAL_ARM = "Follow live arm|Record by hand|Move the real arm"
WITH_A_RECORDING = "Replay|Run again|Save as video|Rename|Delete recording"
NO_RECORDINGS = "Recordings of this world|" + WITH_A_RECORDING
SECTIONS = ("Touches", "Move", "Appearance", "Opening", "Weight", "Transform", "Real arm", "Recordings of this world", "Lamp")
VIEW = "View|Camera|Home (1)|Front (2)|Side (3)|Top (4)|Wrist (5)|Style|" + STYLES + "|Light|" + LIGHTS + "|Save|Picture (P)|Video (V)|Show touches"
PHYSICS_BAR = "Reset|Play physics|Physics|Speed|Gravity like on|Record the world"
RAIL = "Home|Toolbox|World|View|Keys|Hide menu"
HOME = PHYSICS_BAR + "|Select|Move|Scale|Rotate|+ Box|Undo|Save|Explorer|Workspace|SO-101|table|Properties|" + NO_RECORDINGS
READ = "wait-for scene_busy 0 20"  # files are read and written beside the window
SCENE_NAME, PART_NAME, SEARCH, TOOLBOX_SEARCH = "focus 200", "focus 201", "focus 202", "focus 203"  # the text boxes
PICK_ARM = ["click-on View", "click-on Home", "click-on Workspace", "click-on SO-101"]  # From any page: a click on the one that is open hides the menu, and one on a robot that is picked opens it.
OPEN_REAL_ARM = [*PICK_ARM, "click-on Real arm", "wait 0.1"]
SWITCH_ON = [*OPEN_REAL_ARM, "tick Move the real arm", "slide Elbow 0.45", "wait 0.1", "click-on Switch the motors on", "wait 0.2"]
BOX = ["click-on + Box", "key enter"]
THERE = "wait-for gliding 0 3"  # the camera takes half a second to a view


def menu(page: str = "") -> str:
    """What there is to press with a page of the menu open: what is on the page, then the rail of icons beside it."""
    return page + "|" + RAIL if page else RAIL


def plays(name: str) -> list[str]:
    """Gives a recording to the arm that is picked."""
    return ["click-on Recording", f"click-on {name}", "wait 0.1"]


def plays_on_arm(name: str = "wave", again: bool = False) -> list[str]:
    """Plays a recording on the (pretend) real arm. The section with the box is folded at first, and stays open from then on."""
    return [*(PICK_ARM if again else OPEN_REAL_ARM), "tick Move the real arm", *plays(name), "click-on Play physics", "click-on Switch the motors on and play"]


OPEN, NEW = ["click-on World"], ["click-on World", "click-on New", "click-on Home"]


def typed(field: str, text: str) -> list[str]:
    return [f"click-on {field}", f"type ^{text}", "key enter"]


def save_as(name: str) -> list[str]:
    """From Home, and back to it."""
    return ["click-on World", SCENE_NAME, "wait 0.1", f"type ^{name}", "click-on Save", "wait 0.1", READ, "click-on Home"]


def open_world(name: str) -> list[str]:
    """From Home, and back to it. For when nothing is asked about first."""
    return [*OPEN, "wait 0.1", f"click-on {name}", "click-on Open", "wait 0.1", READ, "click-on Home"]


def from_toolbox(*things: str) -> list[str]:
    """Enter puts what was picked on a free place. A click in the view puts it where the mouse is: see test_placing.py."""
    return ["click-on Toolbox", *(step for thing in things for step in (f"click-on {thing}", "key enter")), "click-on Home"]


def made_of(material: str) -> list[str]:
    return ["click-on Material", f"click-on {material}"]


def table_with(**fields) -> list[str]:
    """Picks the table and types these of its fields."""
    return ["click-on table", *(step for name, value in fields.items() for step in typed("Part " + (name.upper() if len(name) == 1 else name), str(value)))]


SMALL_TABLE = dict(x=0, width=14, depth=14, height=30)
SLAB = dict(width=52, depth=40, height=3, x=9)  # Low enough to have no legs, and small: a part beside it stands on a floor that is in the picture.
FROM_SIDES = {"home": ["key 1", THERE], "front": ["key 2", THERE], "side": ["key 3", THERE], "top": ["key 4", THERE], "turned": ["key 1", THERE, "drag 400 90 365 110", "wait 1.6"]}
JOINTS = SERVOS.split("|")
DELETE_ARM = [*PICK_ARM, "click-on Delete", "wait 0.1"]
NO_ARM = "There is no SO-101 here that follows the arm. "
