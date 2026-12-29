# SO-101 simulator

1. Never move the real arm and never use `--live` unless the user asks. `streamer/play_on_arm.py` and `streamer/drive_arm.py` move it, and so does the menu: its two boxes "Move the real arm", on the Arm page and on each recording, are off at each start, so leave them off. In a script the step `untick Move the real arm` makes sure of that, while `click-on` turns the box over.
2. The program must never send the real arm the pose of the arm on screen (`armOnScreen`) while physics is on. Without an arm in the scene, it must start no arm script and send no pose.
3. Write no comments or docstrings, unless leaving one out could cause harm or a bug that no test would catch. Such a comment is one short line that says what would go wrong.
4. Work on your own branch in your own folder beside `main` (`git worktree add -b <task> "../<task>" main`), and keep the `main` folder on main. You may merge and push once every test has passed. Never force-push. Don't delete branches, folders, worlds or recordings unless the user asks.
5. Start every test or render with `tests/turn.sh COMMAND`, and what measures speed or smoothness with `tests/turn.sh --alone COMMAND` and no build beside it. At most two builds at once. While you work, run only the tests of what you changed, and all of them once before merging: `tests/turn.sh python3 tests/run_tests.py`. Never change a test just so that your change passes.
6. Build: `cmake -S simulator -B simulator/build && cmake --build simulator/build -j 4`. Start: `simulator/build/simulator`.
7. `MAP.md` says which file does what and which test covers what. Search in it before you change something. Update it in the same commit when you add, move or delete a file, or when your change alters what a file does or which test covers it.
