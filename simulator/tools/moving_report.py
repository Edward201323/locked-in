#!/usr/bin/env python3
"""Holds the traced view's moving pictures against the finished ones of the same moments. moving_pictures.cpp saved them.

    moving_report.py FOLDER VERSION [VERSION ...] [--scenes wrist-roll-0,...] [--where]

FOLDER has one folder for each version, with what `moving_pictures moving` saved, and "finished" and "surfaces" with the rest.
In grey levels of 255, lower is calmer:

    blotch   wrong spots of 2 to 12 pixels on paper, table and white plastic, root mean square
    boil     how much those spots change from one picture to the next
    grain    the same as blotch, for spots of 0.6 to 2 pixels
    patch    the blotch that only two in a hundred blocks of 16 pixels are above
    specks   pixels in a million that stand out from those around by over 24, where the finished picture has none
    shine    the same as blotch on bare metal, which blotch leaves out
    dark     spots of 0.6 to 12 pixels on dark parts such as the servos, which blotch leaves out too
    flicker  how much shine and dark together change from one picture to the next
    all      the difference of all pixels, root mean square

Only the moments that every version has are compared. --where tells what share of the blotches lies on which surface, and how strong they are there.
"""

import argparse
import pathlib
import re
import warnings
from concurrent.futures import ProcessPoolExecutor

import cv2
import numpy as np

PAPER, TABLE, DARK, PLASTIC, METAL, OTHER = range(1, 7)
NAMES = ["blotch", "boil", "grain", "patch", "specks", "shine", "dark", "flicker", "all"]
BLOCK = 16


def raw(path):
    width, height = map(int, re.search(r"-(\d+)x(\d+)\.", path.name).groups())
    return np.fromfile(path, np.uint8).reshape(height, width, -1)


def grey(path, like=None):
    picture = raw(path)[..., :3]
    if like is not None and picture.shape[:2] != like:
        picture = cv2.resize(picture, like[::-1], interpolation=cv2.INTER_LINEAR)
    return cv2.cvtColor(picture.copy(), cv2.COLOR_BGR2GRAY).astype(np.float32)


def disc(size):
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))


def blur(picture, sigma):
    return cv2.GaussianBlur(picture, (0, 0), sigma, borderType=cv2.BORDER_REPLICATE)


def blur_within(picture, mask, sigma):
    return blur(picture * mask, sigma) / np.maximum(blur(mask, sigma), 1e-2)


def zones(finished, surfaces):
    """Where paper and table, plastic, metal and dark parts are, without their outlines and without small dark holes."""
    thing, kind = surfaces[..., 0], surfaces[..., 1]
    of = lambda number: (kind == number).astype(np.uint8)
    flat = np.maximum(cv2.erode(of(PAPER), disc(3)), cv2.erode(of(TABLE), disc(3))) > 0
    around = cv2.boxFilter((kind > TABLE).astype(np.float32), -1, (19, 19))
    white = cv2.boxFilter(of(PLASTIC).astype(np.float32), -1, (19, 19))
    holes = (cv2.morphologyEx(finished, cv2.MORPH_CLOSE, disc(9)) - finished > 25) & (around > 0.98) & (white > 0.6)
    holes = cv2.dilate(holes.astype(np.uint8), disc(5)) > 0
    inside = cv2.dilate(thing, disc(5)) == cv2.erode(thing, disc(5))
    return flat, (kind == PLASTIC) & inside & ~holes, (kind == METAL) & inside, (kind == DARK) & inside


def spots(difference, places, small, large):
    result = np.zeros_like(difference)
    for place in places:
        mask = place.astype(np.float32)
        result += (blur_within(difference, mask, small) - blur_within(difference, mask, large)) * mask
    return result


def specks_in(moving, finished):
    out = lambda picture: np.abs(picture - cv2.medianBlur(picture.astype(np.uint8), 5))
    return (out(moving) > 24) & (cv2.dilate(out(finished), np.ones((5, 5))) < 12)


def rms(values, mask):
    return float(np.sqrt((values[mask] ** 2).mean())) if mask.any() else np.nan


def in_blocks(values):
    height, width = (side // BLOCK * BLOCK for side in values.shape)
    return values[:height, :width].reshape(height // BLOCK, BLOCK, -1, BLOCK).sum((1, 3))


def worst_blocks(values, mask):
    count = in_blocks(mask.astype(np.float32))
    strength = np.sqrt(in_blocks((values * mask) ** 2) / np.maximum(count, 1))
    return float(np.percentile(strength[count > 100], 98))


def compare(job):
    cv2.setNumThreads(1)
    np.seterr(all="ignore")
    moving, finished, surfaces, following = job
    kind = raw(surfaces)[..., 1]
    still = grey(finished)
    difference = grey(moving, still.shape) - still
    flat, plastic, metal, dark = zones(still, raw(surfaces))
    here = flat | plastic
    blotch = spots(difference, (flat, plastic), 2, 12)
    boil = flicker = np.nan
    if following:
        moving_next, finished_next, surfaces_next = following
        still_next = grey(finished_next)
        difference_next = grey(moving_next, still.shape) - still_next
        flat_next, plastic_next, metal_next, dark_next = zones(still_next, raw(surfaces_next))
        blotch_next = spots(difference_next, (flat_next, plastic_next), 2, 12)
        boil = rms(blotch_next - blotch, here & (flat_next | plastic_next))
        change = spots(difference_next, (metal_next, dark_next), 0.6, 12) - spots(difference, (metal, dark), 0.6, 12)
        flicker = rms(change, (metal & metal_next) | (dark & dark_next))
    row = [rms(blotch, here), boil, rms(spots(difference, (flat, plastic), 0.6, 2), here), worst_blocks(blotch, here),
           float(specks_in(still + difference, still).mean() * 1e6), rms(spots(difference, (metal,), 2, 12), metal),
           rms(spots(difference, (dark,), 0.6, 12), dark), flicker, rms(difference, np.ones_like(here))]
    energy = float((blotch[here] ** 2).sum())
    by_kind = []
    for number in (PAPER, TABLE, PLASTIC):
        mask = here & (kind == number)
        by_kind += [float((blotch[mask] ** 2).sum()) / energy, rms(blotch, mask), float(mask.mean())]
    specks = specks_in(still + difference, still)
    by_kind += [float((specks & (kind == number)).sum() / max(specks.sum(), 1)) for number in range(1, 7)]
    return row, by_kind


def numbered(folder, letter):
    return {int(path.name.split("-")[1]): path for path in folder.glob(letter + "-*")}


def main():
    options = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    options.add_argument("folder", type=pathlib.Path)
    options.add_argument("versions", nargs="+")
    options.add_argument("--scenes", default="")
    options.add_argument("--where", action="store_true")
    options = options.parse_args()
    warnings.simplefilter("ignore")
    jobs, places = [], []
    for version in options.versions:
        for folder in sorted((options.folder / version).iterdir()):
            if options.scenes and folder.name not in options.scenes.split(","):
                continue
            moving = numbered(folder, "f")
            finished = numbered(options.folder / "finished" / folder.name, "f")
            surfaces = numbered(options.folder / "surfaces" / folder.name, "m")
            in_all = [set(numbered(options.folder / other / folder.name, "f")) for other in options.versions
                      if (options.folder / other / folder.name).exists()]
            for number in sorted(set.intersection(set(finished), set(surfaces), *in_all)):
                after = number + 1
                has_next = after in moving and after in finished and after in surfaces
                following = (moving[after], finished[after], surfaces[after]) if has_next else None
                jobs.append((moving[number], finished[number], surfaces[number], following))
                places.append((folder.name, version))
    rows = {}
    with ProcessPoolExecutor(5) as workers:
        for place, result in zip(places, workers.map(compare, jobs)):
            rows.setdefault(place, []).append(result)
    mean = {place: np.nanmean([row for row, _ in results], 0) for place, results in rows.items()}
    print(f"{'scene':15}{'version':18}" + "".join(f"{name:>8}" for name in NAMES) + "  pictures")
    show = lambda values: "".join(f"{value:8.1f}" if name == "specks" else f"{value:8.3f}" for name, value in zip(NAMES, values))
    for scene in sorted({place[0] for place in rows}):
        for version in options.versions:
            if (scene, version) in rows:
                print(f"{scene:15}{version:18}{show(mean[scene, version])}{len(rows[scene, version]):6}")
    groups = sorted({scene.split("-")[0] for scene, _ in rows})
    for group in groups:
        scenes = [scene for scene in {place[0] for place in rows} if scene.split("-")[0] == group]
        for version in options.versions:
            known = [mean[scene, version] for scene in scenes if (scene, version) in mean]
            if known:
                print(f"{group + ', all':15}{version:18}{show(np.mean(known, 0))}")
    if options.where:
        print("\nshare of the blotches, their strength, share of the picture; then the share of the specks")
        for (scene, version), results in sorted(rows.items()):
            values = np.nanmean([by_kind for _, by_kind in results], 0)
            text = "  ".join(f"{name} {values[3 * i]:4.0%} {values[3 * i + 1]:5.2f} {values[3 * i + 2]:4.0%}"
                             for i, name in enumerate(("paper", "table", "plastic")))
            names = ("paper", "table", "dark", "plastic", "metal", "other")
            print(f"{scene:15}{version:18}{text}  |  " + " ".join(f"{n} {v:.0%}" for n, v in zip(names, values[9:])))


if __name__ == "__main__":
    main()
