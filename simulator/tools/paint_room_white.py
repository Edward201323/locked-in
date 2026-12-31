#!/usr/bin/env python3
"""Paints the two patterned walls of simulator/assets/small_empty_room_1_2k.hdr white and writes the _white_ file beside it."""

from pathlib import Path

import numpy as np

ASSETS = Path(__file__).resolve().parents[1] / "assets"
PHOTO = ASSETS / "small_empty_room_1_2k.hdr"
WHITE = ASSETS / "small_empty_room_1_white_2k.hdr"

LEFT_EDGE, CORNER, RIGHT_EDGE = 153, 399, 692
TOP_OF_BACK_WALL = [(154, 385.5), (219, 385.5), (260, 387), (300, 390), (340, 395), (380, 401), (398, 403.5)]
TOP_OF_SIDE_WALL = [(399, 403), (420, 393), (440, 385), (480, 366.5), (500, 360), (540, 347), (580, 336.5), (620, 329), (660, 324.5), (690, 321.5)]
BOTTOM_OF_BACK_WALL = [(154, 688), (180, 689.5), (220, 691), (260, 689), (300, 686), (340, 680.5), (380, 671.5), (396, 669)]
BOTTOM_OF_SIDE_WALL = [(400, 672), (420, 684), (440, 695), (460, 706), (480, 717), (500, 726), (540, 740), (580, 750.5), (620, 759), (660, 764.5), (690, 767)]
SOCKET = (305, 316, 567, 587)

WINDOW_COLUMN = 1247.0
LOW = np.array([-1.59, -0.965, -1.0])
HIGH = np.array([1.245, 0.965, 0.67])
CAMERA_HEIGHT_METRES = 1.557
WINDOW_LOW = np.array([-0.50, -1.32]) / CAMERA_HEIGHT_METRES
WINDOW_HIGH = np.array([0.57, 0.62]) / CAMERA_HEIGHT_METRES
PATCH = 0.08


def read_hdr(path):
    data = path.read_bytes()
    start = data.index(b"\n\n") + 2
    end = data.index(b"\n", start)
    size = data[start:end].split()
    height, width = int(size[1]), int(size[3])
    at = end + 1
    rgbe = np.zeros((height, width, 4), np.uint8)
    for row in range(height):
        at += 4
        for channel in range(4):
            x = 0
            while x < width:
                count = data[at]
                if count > 128:
                    count -= 128
                    rgbe[row, x : x + count, channel] = data[at + 1]
                    at += 2
                else:
                    rgbe[row, x : x + count, channel] = np.frombuffer(data, np.uint8, count, at + 1)
                    at += 1 + count
                x += count
    return data[:start], rgbe


def light_of(rgbe):
    return rgbe[..., :3] * np.exp2(rgbe[..., 3:].astype(float) - 136) * (rgbe[..., 3:] > 0)


def rgbe_of(light):
    most = light.max(axis=2)
    exponent = np.where(most > 1e-30, np.frexp(np.maximum(most, 1e-30))[1], -128)
    mantissa = np.clip(np.rint(light * np.exp2(8.0 - exponent)[..., None]), 0, 255)
    return np.dstack([mantissa, exponent + 128]).astype(np.uint8)


def packed_row(values):
    out, plain, x = bytearray(), bytearray(), 0
    changes = np.flatnonzero(np.diff(values)) + 1
    for start, end in zip(np.r_[0, changes], np.r_[changes, len(values)]):
        while end - start >= 4:
            count = min(end - start, 127)
            if plain:
                out += bytes([len(plain)]) + plain
                plain = bytearray()
            out += bytes([128 + count, values[start]])
            start += count
        for x in range(start, end):
            plain.append(values[x])
            if len(plain) == 128:
                out += bytes([128]) + plain
                plain = bytearray()
    return out + (bytes([len(plain)]) + plain if plain else b"")


def write_hdr(path, header, rgbe):
    height, width = rgbe.shape[:2]
    out = bytearray(header + b"-Y %d +X %d\n" % (height, width))
    for row in rgbe:
        out += bytes([2, 2, width >> 8, width & 255])
        for channel in range(4):
            out += packed_row(row[:, channel])
    path.write_bytes(out)


def edge_rows(points, width, height):
    columns, rows = np.array(points, float).T
    slope = np.tan((height / 2 - rows) / height * np.pi)
    turn = columns / width * 2 * np.pi
    (a, b), *_ = np.linalg.lstsq(np.c_[np.cos(turn), np.sin(turn)], slope, rcond=None)
    every = (np.arange(width) + 0.5) / width * 2 * np.pi
    fitted = height / 2 - np.arctan(a * np.cos(every) + b * np.sin(every)) / np.pi * height
    print("edge off by at most %.2f pixels" % np.abs(np.interp(columns, np.arange(width) + 0.5, fitted) - rows).max())
    return fitted


def places_on_box(directions):
    with np.errstate(divide="ignore"):
        far = np.where(directions > 0, HIGH, LOW) / np.where(directions == 0, 1e-12, directions)
    axis = far.argmin(axis=-1)
    return directions * far.min(axis=-1, keepdims=True), axis


def smooth_light(light, across, up, chosen, wanted):
    u = 2 * (across[wanted] - across[chosen].min()) / np.ptp(across[chosen]) - 1
    v = 2 * (up[wanted] - up[chosen].min()) / np.ptp(up[chosen]) - 1
    terms = [u**i * v**j for i in range(4) for j in range(4 - i)]
    terms += [np.exp(-(1 + s * w) / 0.12) for s in (-1, 1) for w in (u, v)]
    basis = np.stack(terms, axis=-1)
    known = np.log(np.maximum(light[chosen], 1e-6))
    factors, *_ = np.linalg.lstsq(basis[chosen[wanted]], known, rcond=None)
    smooth = light.copy()
    smooth[wanted] = np.exp(basis @ factors)
    return smooth


def patches_of_box():
    places, normals, areas = [], [], []
    for axis in range(3):
        a, b = [other for other in range(3) if other != axis]
        counts = [int(round((HIGH[other] - LOW[other]) / PATCH)) for other in (a, b)]
        sides = [LOW[o] + (np.arange(n) + 0.5) / n * (HIGH[o] - LOW[o]) for o, n in zip((a, b), counts)]
        for wall in (LOW, HIGH):
            grid = np.zeros((counts[0], counts[1], 3))
            grid[..., a], grid[..., b] = np.meshgrid(*sides, indexing="ij")
            grid[..., axis] = wall[axis]
            normal = np.zeros(3)
            normal[axis] = 1 if wall is LOW else -1
            places.append(grid.reshape(-1, 3))
            normals.append(np.tile(normal, (counts[0] * counts[1], 1)))
            areas.append(np.full(counts[0] * counts[1], np.prod([(HIGH[o] - LOW[o]) / n for o, n in zip((a, b), counts)])))
    return np.concatenate(places), np.concatenate(normals), np.concatenate(areas)


def share_seen(places, normals, areas):
    toward = places[None] - places[:, None]
    distance2 = (toward**2).sum(axis=2) + 1e-12
    leaving = np.maximum(np.einsum("ijk,ik->ij", toward, normals), 0)
    arriving = np.maximum(-np.einsum("ijk,jk->ij", toward, normals), 0)
    share = leaving * arriving * areas / (np.pi * distance2**2)
    return share / np.maximum(share.sum(axis=1, keepdims=True), 1)


def main():
    header, rgbe = read_hdr(PHOTO)
    photo = light_of(rgbe)
    height, width = photo.shape[:2]
    column, row = np.meshgrid(np.arange(width) + 0.5, np.arange(height) + 0.5)
    turn = (WINDOW_COLUMN - column) / width * 2 * np.pi
    rise = (0.5 - row / height) * np.pi
    directions = np.stack([np.cos(rise) * np.cos(turn), np.cos(rise) * np.sin(turn), np.sin(rise)], axis=-1)
    place, axis = places_on_box(directions)

    socket = (column > SOCKET[0]) & (column < SOCKET[1]) & (row > SOCKET[2]) & (row < SOCKET[3])
    walls = [
        (LEFT_EDGE, CORNER, TOP_OF_BACK_WALL, BOTTOM_OF_BACK_WALL, 0),
        (CORNER, RIGHT_EDGE, TOP_OF_SIDE_WALL, BOTTOM_OF_SIDE_WALL, 1),
    ]
    estimates, covers = [], []
    for left, right, top_points, bottom_points, facing in walls:
        top, bottom = (edge_rows(points, width, height) for points in (top_points, bottom_points))
        cover = np.clip(row - top + 1, 0, 1) * np.clip(bottom - row + 1, 0, 1)
        cover *= (column > left) & (column < right) & ~socket
        inside = (row > top + 2) & (row < bottom - 2) & (column > left + 2) & (column < right - 2) & ~socket
        shift = np.clip((HIGH if facing == 1 else LOW)[facing] / np.where(directions[..., facing] == 0, 1e-9, directions[..., facing]), 0, 50)
        across, up = directions[..., 1 - facing] * shift, directions[..., 2] * shift
        estimates.append(smooth_light(photo, across, up, inside, cover > 0))
        covers.append(cover)

    rows = np.arange(350, 750)
    beside = photo[rows][:, 693:700].mean(axis=1)
    paper = estimates[1][rows][:, 686:690].mean(axis=1)
    lighter = np.exp(np.log(beside / paper).mean(axis=0))
    print("white paint throws back", lighter.round(3), "times what the pattern does")

    painted = photo.copy()
    for estimate, cover in zip(estimates, covers):
        painted += cover[..., None] * (estimate * lighter - photo)

    places, normals, areas = patches_of_box()
    owner = np.zeros(column.shape, int)
    seen = np.arange(len(places))
    for wall_axis in range(3):
        for sign in (1, -1):
            chosen = (axis == wall_axis) & (np.sign(directions[..., wall_axis]) == -sign)
            mine = seen[normals[:, wall_axis] == sign]
            others = [o for o in range(3) if o != wall_axis]
            counts = [int(round((HIGH[o] - LOW[o]) / PATCH)) for o in others]
            cell = [np.clip(((place[chosen][:, o] - LOW[o]) / (HIGH[o] - LOW[o]) * n).astype(int), 0, n - 1) for o, n in zip(others, counts)]
            owner[chosen] = mine[cell[0] * counts[1] + cell[1]]
    weight = np.cos(rise)
    of_patch = np.bincount(owner.ravel(), weight.ravel(), len(places))
    average = lambda image: np.stack([np.bincount(owner.ravel(), (image[..., c] * weight).ravel(), len(places)) for c in range(3)], axis=1) / np.maximum(of_patch, 1e-9)[:, None]
    before, after = average(photo), average(painted)
    share = share_seen(places, normals, areas)
    arriving = share @ before
    in_window = (normals[:, 0] == -1) & np.all((places[:, 1:] > WINDOW_LOW) & (places[:, 1:] < WINDOW_HIGH), axis=1)
    paint = np.clip(after / arriving, 0, 0.9) * ~in_window[:, None]
    added = np.zeros_like(before)
    for _ in range(60):
        added = paint * (share @ (after - before + added))
    gain = 1 + share @ (after - before + added) / arriving
    gain[in_window] = 1
    print("light on the walls grows by %.1f to %.1f %%, on average %.1f %%" % (100 * gain.min() - 100, 100 * gain.max() - 100, 100 * gain[~in_window].mean() - 100))
    print("paint of the white walls:", np.median((after * gain / (arriving * gain))[(normals[:, 1] == -1)], axis=0).round(2))

    gain_image = gain[owner]
    reach = 12
    window_image = in_window[owner][..., None]
    smoothed = np.where(window_image, np.nan, gain_image)
    for along in (0, 1):
        stack = [np.roll(smoothed, k, axis=along) for k in range(-reach, reach + 1)]
        smoothed = np.nanmean(np.stack(stack), axis=0)
    write_hdr(WHITE, header, rgbe_of(painted * np.where(window_image, 1, np.nan_to_num(smoothed, nan=1))))


main()
