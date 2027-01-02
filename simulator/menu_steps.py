STYLE_LABELS = "Traced|Studio"
LIGHT_LABELS = "Studio|Daylight|Desk lamp|Room"
GRID_LABEL = "10 cm grid (G)"
JOINT_LABELS = "Shoulder pan|Shoulder lift|Elbow|Wrist flex|Wrist roll|Gripper"
ARM_LABELS = "Hold still|Sliders|Recording|" + JOINT_LABELS + "|Grab a thing|Back to rest|Wrist view (5)"
ARM_LABELS_WITH_A_RECORDING = "Hold still|Sliders|Recording|RECORDINGS|Loop|As the real arm|Try it in 100 slightly wrong worlds|Grab a thing|Back to rest|Wrist view (5)"
REAL_ARM_LABELS = "Follow live arm|Record by hand"
RECORDING_LABELS = "Replay|Run again|Save as video|Rename|Delete recording"
RECORDINGS_SECTION_LABELS = "Recordings of this world|" + RECORDING_LABELS
PROPERTIES_SECTIONS = (
    "Touches", "Move", "In 100 slightly wrong worlds", "Appearance", "Opening", "Weight", "Transform", "Real arm", "Recordings of this world", "Lamp",
)
VIEW_PAGE_LABELS = (
    "View|Camera|Home (1)|Front (2)|Side (3)|Top (4)|Wrist (5)|Light|"
    + LIGHT_LABELS
    + "|Save|Picture (P)|Video (V)|Show touches"
)
SETTINGS_PAGE_LABELS = (
    "Settings|Real arm|Move the real arm|Picture quality|" + STYLE_LABELS
    + "|Blur of saved pictures|Sharp|f/8|f/4|Wrist camera|Wrist camera"
)
PHYSICS_BAR_LABELS = "Reset|Play physics|Physics|Speed|Gravity like on|Record the world"
RAIL_LABELS = "Home|Toolbox|World|View|Settings|Keys|Hide menu"
HOME_PAGE_LABELS = (
    PHYSICS_BAR_LABELS
    + "|Select|Move|Scale|Rotate|+ Box|Undo|Save|Explorer|Workspace|SO-101|table|Properties|"
    + RECORDINGS_SECTION_LABELS
)
WAIT_FOR_FILES = "wait-for scene_busy 0 60"
WAIT_FOR_ARM_SCRIPT = "wait-for arm_script_sends 1 20"
WAIT_FOR_ARM_SLIDERS = "wait-for have_ranges 1 20"
WAIT_UNTIL_REAL_ARM_ARRIVES = ["wait 0.3", "wait-for real_arm_at_goal 1 30", "wait 0.2"]
WAIT_UNTIL_ARM_SCRIPT_ENDS = "wait-for source None 100"
WAIT_UNTIL_REAL_ARM_RESTS = ["wait-for source None 40", "wait 0.1"]
FOCUS_SCENE_NAME = "focus 200"
FOCUS_PART_NAME = "focus 201"
FOCUS_SEARCH = "focus 202"
FOCUS_TOOLBOX_SEARCH = "focus 203"
PICK_ARM = ["click-on View", "click-on Home", "click-on Workspace", "click-on SO-101"]
OPEN_REAL_ARM_SECTION = [*PICK_ARM, "click-on Real arm", "wait 0.1"]
TICK_REAL_ARM = ["click-on Settings", "tick Move the real arm", "click-on Home"]
UNTICK_REAL_ARM = ["click-on Settings", "untick Move the real arm", "click-on Home"]
SWITCH_MOTORS_ON = [
    *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, "slide Elbow 0.45", "wait 0.1", "click-on Switch the motors on",
    WAIT_FOR_ARM_SLIDERS,
]
ADD_BOX = ["click-on + Box", "key enter"]
WAIT_FOR_CAMERA = "wait-for gliding 0 3"
WAIT_UNTIL_ARM_ARRIVES = ["wait 0.3", "wait-for chosen_moving 0 20", "wait 0.2"]
WAIT_UNTIL_BALL_LET_GO = "wait-for ik_grabbed 0 10"
WAIT_UNTIL_RECORDING_PLAYS = "wait-for chosen_usable 0 20"
WAIT_UNTIL_PLAYING_RECORDING_ENDS = ["wait-for chosen_usable 1 60", "wait 0.2"]
WAIT_UNTIL_RECORDING_ENDS = [WAIT_UNTIL_RECORDING_PLAYS, *WAIT_UNTIL_PLAYING_RECORDING_ENDS]


def labels_with_rail(page: str = "") -> str:
    return page + "|" + RAIL_LABELS if page else RAIL_LABELS


def play_recording(name: str) -> list[str]:
    return ["click-on Recording", f"click-on {name}", "wait 0.1"]


def play_on_real_arm(name: str = "wave", again: bool = False) -> list[str]:
    return [
        *(PICK_ARM if again else OPEN_REAL_ARM_SECTION), *TICK_REAL_ARM, *play_recording(name),
        "click-on Play physics", "click-on Switch the motors on and play", WAIT_FOR_ARM_SCRIPT,
    ]


GO_TO_WORLD_PAGE, NEW_WORLD = ["click-on World"], ["click-on World", "click-on New", "click-on Home"]


def type_in(field: str, text: str) -> list[str]:
    return [f"click-on {field}", f"type ^{text}", "key enter"]


def save_as(name: str) -> list[str]:
    return [
        "click-on World", FOCUS_SCENE_NAME, "wait 0.1", f"type ^{name}", "click-on Save", "wait 0.1", WAIT_FOR_FILES,
        "click-on Home",
    ]


def open_world(name: str) -> list[str]:
    return [
        *GO_TO_WORLD_PAGE, "wait 0.1", f"click-on {name}", "click-on Open", "wait 0.1", WAIT_FOR_FILES, "click-on Home",
    ]


def add_from_toolbox(*things: str) -> list[str]:
    return [
        "click-on Toolbox",
        *(step for thing in things for step in (f"click-on {thing}", "key enter")),
        "click-on Home",
    ]


def set_material(material: str) -> list[str]:
    return ["click-on Material", f"click-on {material}"]


def set_table(**fields) -> list[str]:
    return [
        "click-on table",
        *(
            step
            for name, value in fields.items()
            for step in type_in("Part " + (name.upper() if len(name) == 1 else name), str(value))
        ),
    ]


SMALL_TABLE = dict(x=0, width=14, depth=14, height=30)
LOW_LEGLESS_TABLE = dict(width=52, depth=40, height=3, x=9)
LOOK_FROM = {
    "home": ["key 1", WAIT_FOR_CAMERA],
    "front": ["key 2", WAIT_FOR_CAMERA],
    "side": ["key 3", WAIT_FOR_CAMERA],
    "top": ["key 4", WAIT_FOR_CAMERA],
    "turned": ["key 1", WAIT_FOR_CAMERA, "drag 400 90 365 110", "wait 1.6"],
}
JOINT_NAMES = JOINT_LABELS.split("|")
DELETE_ARM = [*PICK_ARM, "click-on Delete", "wait 0.1"]
NO_ARM_MESSAGE = "There is no SO-101 here that follows the arm. "
