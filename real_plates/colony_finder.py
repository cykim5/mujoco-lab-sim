"""Find pickable colonies on a real plate photograph.

Written against Peter's plates, which are backlit on a light box and
photographed several to a sheet with a ruler alongside. Three things
about those images drive the whole design.

The light box puts a strong blue cast on everything, so hue is useless
as written: the background sits at a cyan hue and so does the growth.
What separates them is that cyanobacteria are green relative to their
own surroundings, so the measure used here is greenness, the green
channel minus the average of red and blue.

The plates carry handwriting and sector lines in black marker, drawn
over the agar and crossing the field. Marker is neutral dark, growth is
green dark, so greenness rejects the writing that a brightness
threshold would pick up.

Most of what is on these plates is confluent streak, not colonies. A
colony picker cannot touch confluent growth: it needs a colony with
clear agar around it. So the job is not "find the green" but "find the
green that is small, round, and alone".

  python colony_finder.py raw/plate_3.webp --out annotated/
"""

import argparse
import json
import pathlib

import warnings

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage
from skimage.feature import canny
from skimage.draw import line
from skimage.measure import label, regionprops
from skimage.morphology import binary_closing, binary_dilation, disk
from skimage.transform import (hough_circle, hough_circle_peaks,
                               probabilistic_hough_line, rescale)

# A standard petri dish. Everything in millimetres comes from this, so
# it is the one number worth checking against the ruler in the photo.
warnings.filterwarnings('ignore', category=FutureWarning)

DISH_MM = 90.0        # only a fallback, used when no ruler is found
RULER_MIN_PEAK = 30.0  # how much the tick comb must stand out to be believed

GREEN_RATIO = 1.8     # confluent growth sits near 3.0, bare agar near 1.2
COLONY_RATIO = 1.25
# Blue minus green. Under a blue light box this is what separates growth
# from ink: cyanobacteria absorb blue, so growth goes neutral or negative
# here, while black pen keeps the backlight's blue cast and sits near 20.
# Measured on these plates, confluent growth runs -6 to 9.5 and the marks
# the detector was keeping ran 16 to 20, which is how the pen marks were
# caught. The green over red ratio does not see this at all.
BLUE_MINUS_GREEN_MAX = 12.0   # a single colony is far less green than a streak
DARKER_THAN_AGAR = 14.0   # luminance below the local background
MIN_COLONY_MM = 0.4   # smaller than this is dust or speckle
MAX_COLONY_MM = 2.5   # larger than this is a patch or merged growth
MIN_ROUNDNESS = 0.55  # 1.0 is a perfect circle; streak fragments score low
CLEARANCE_MM = 1.0    # bare agar needed around a colony to get a loop in
# Smallest blob whose perimeter, and so whose roundness, can be
# believed. Measured, not guessed: below about a dozen pixels the
# perimeter estimate breaks down and roundness comes out above 1,
# which is impossible for any real shape.
MIN_SHAPE_PX = 12

STREAK_MM2 = 15.0     # growth bigger than this is confluent, not a colony
CLOSE_MM = 0.7        # bridges the gaps a threshold opens in a solid streak


def tick_pitch(signal):
    """Pixels per millimetre from a line of ruler ticks.

    The ticks are a comb, so the whole comb is fitted at once rather
    than trusting the gap between any two of them. Returns the pitch and
    how far the peak stands above the rest of the spectrum, which is
    what separates a real ruler from anything else that repeats.
    """
    signal = signal - signal.mean()
    n = len(signal)
    freq = np.fft.rfftfreq(n)
    power = np.abs(np.fft.rfft(signal * np.hanning(n))) ** 2
    window = (freq > 1 / 12.0) & (freq < 1 / 3.5)
    if window.sum() < 3:
        return None, 0.0
    peak = np.argmax(power[window])
    i = int(np.where(freq == freq[window][peak])[0][0])
    if i < 1 or i + 1 >= len(power):
        return None, 0.0
    a, b, c = power[i - 1], power[i], power[i + 1]
    shift = 0.5 * (a - c) / (a - 2 * b + c)
    pitch = 1.0 / (freq[i] + shift * (freq[1] - freq[0]))
    return pitch, power[window][peak] / power[window].mean()


def ruler_scale(rgb):
    """Millimetres per pixel, read off the ruler in the photograph.

    Every one of these pictures has a ruler laid beside the plates, so
    the scale can be measured instead of assumed. That matters: the
    alternative is to assume a dish diameter, and a 90 mm dish and a
    100 mm dish differ by eleven percent, which lands straight in every
    size this program reports.

    Both edges are searched, and whichever agrees is averaged, because
    the horizontal and vertical scales differ by a few percent from the
    camera being off to one side.
    """
    gray = np.asarray(Image.fromarray(rgb).convert("L")).astype(float)
    h, w = gray.shape
    found = []
    for x in range(0, min(300, w // 4), 8):
        pitch, strength = tick_pitch(-(gray[int(h * 0.1):int(h * 0.9),
                                            x:x + 20].mean(axis=1)))
        if pitch is not None and 3.5 < pitch < 12.0:
            found.append((strength, pitch, "left"))
    for y in range(h - 1, max(h - 300, 0), -8):
        pitch, strength = tick_pitch(-(gray[y - 20:y,
                                            int(w * 0.1):int(w * 0.9)].mean(axis=0)))
        if pitch is not None and 3.5 < pitch < 12.0:
            found.append((strength, pitch, "bottom"))
    best = {}
    for strength, pitch, edge in found:
        if edge not in best or strength > best[edge][0]:
            best[edge] = (strength, pitch)
    good = [v for v in best.values() if v[0] >= RULER_MIN_PEAK]
    if len(good) == 0:
        return None, None
    pitch = float(np.mean([v[1] for v in good]))
    return 1.0 / pitch, {"px_per_mm": round(pitch, 3),
                         "edges": len(good),
                         "peak_strength": round(max(v[0] for v in good), 1)}


def green_ratio(rgb):
    """Green channel over red channel.

    The first version subtracted red and blue from green instead, and
    that measure fails on exactly the pixels that matter. Dense
    cyanobacteria are very dark, around RGB 16, 49, 60, so the
    difference comes out near 11 while a thin streak edge scores 30.
    Thresholding on it kept the edges and dropped the cores, so the
    mask traced outlines around the streaks and those outlines broke
    into round fragments that passed for colonies.

    The ratio does not have that problem, because it does not care how
    dark the pixel is. Growth sits near 3.0, while agar and black
    marker both sit near 1.17, so one threshold separates growth from
    the writing as well as from the background.
    """
    rgb = rgb.astype(float)
    return rgb[..., 1] / (rgb[..., 0] + 1.0)


def find_plates(rgb, expected=None):
    """Locate the petri dishes. Returns [(row, col, radius), ...]."""
    scale = 0.4
    grey = rescale(rgb.astype(float).mean(axis=2) / 255.0, scale,
                   anti_aliasing=True)
    edges = canny(grey, sigma=2.0, low_threshold=0.05, high_threshold=0.15)
    short_side = min(grey.shape[0], grey.shape[1])
    radii = np.arange(int(short_side * 0.13), int(short_side * 0.30), 4)
    accumulator = hough_circle(edges, radii)
    count = 8 if expected is None else expected
    _, cx, cy, rad = hough_circle_peaks(
        accumulator, radii, total_num_peaks=count * 3,
        min_xdistance=int(short_side * 0.18),
        min_ydistance=int(short_side * 0.18))

    plates = []
    for x, y, r in zip(cx, cy, rad):
        # Circles running off the sheet are the ruler or the sheet edge.
        if x - r < -r * 0.15 or y - r < -r * 0.15:
            continue
        if x + r > grey.shape[1] + r * 0.15 or y + r > grey.shape[0] + r * 0.15:
            continue
        if any((x / scale - px) ** 2 + (y / scale - py) ** 2 < (pr * 0.8) ** 2
               for px, py, pr in plates):
            continue
        plates.append((int(x / scale), int(y / scale), int(r / scale)))
        if expected is not None and len(plates) >= expected:
            break
    plates.sort(key=lambda p: (p[1], p[0]))
    return plates


def local_background(rgb, inside):
    """Agar brightness across the plate, which is not flat.

    The light box falls off towards the edges, so one number for the
    whole plate would call the rim dark and find colonies in the
    vignetting.
    """
    lum = rgb.astype(float).mean(axis=2)
    small = lum[::4, ::4]
    smooth = ndimage.median_filter(small, size=25)
    return np.kron(smooth, np.ones((4, 4)))[:lum.shape[0], :lum.shape[1]]


def growth_mask(rgb, plate, inset=0.93):
    """Growth inside one plate, confluent and single colonies both.

    These need two different tests, which is the thing the earlier
    versions got wrong. Dense streak runs at a green to red ratio near
    3.0 and a single threshold on that finds it cleanly. A single
    colony does not: it is small and thin enough to be half agar, so it
    measures about 1.32 against bare agar at 1.22, and the same
    threshold misses every one of them.

    What a colony does do is sit clearly darker than the agar around
    it. Darkness alone would also take the handwriting, so the weak
    colour cut goes on top: marker is neutral at about 1.17, a colony
    is green at about 1.32. The margin is thin and it is the weakest
    part of this detector.
    """
    x, y, r = plate
    rows, cols = np.ogrid[:rgb.shape[0], :rgb.shape[1]]
    inside = (rows - y) ** 2 + (cols - x) ** 2 <= (r * inset) ** 2

    ratio = green_ratio(rgb)
    lum = rgb.astype(float).mean(axis=2)
    background = local_background(rgb, inside)

    confluent = (ratio > GREEN_RATIO) & inside
    single = (lum < background - DARKER_THAN_AGAR) & (ratio > COLONY_RATIO) & inside
    return confluent | single, inside, confluent


DIVIDER_MM = 0.8      # how far from a divider line still counts as on it
DIVIDER_DARK = 10.0   # how much darker than agar a line pixel is
DIVIDER_LENGTH = 0.60  # a divider runs at least this much of the dish across


def sector_lines(rgb, plate, background, inside, confluent, mm_per_px):
    """Mask of the marker lines that divide a plate into sectors.

    These are drawn on the lid in black and run across the dish. Colour
    cannot catch them: a thin dark line over green-lit agar still reads
    green, at a green to red ratio around 1.3 to 2.5, overlapping real
    colonies. Measuring it on all 20 dishes killed that idea.

    The first version of this asked, for every angle out of the dish
    centre, whether that ray was mostly dark. It failed in both
    directions at once. A line drawn slightly off centre follows no
    single ray, so real dividers were missed, and a long streak lying
    near a radius read as a line, so false ones were found: 9 to 23
    angles on dishes with six dividers, and up to 17 on streak plates
    with none. Five of the seven colonies the detector still reported on
    sector plates were sitting on divider lines it had missed.

    So the lines are found as lines. A Hough line detector does not care
    where the centre is or whether the line passes through it. Growth is
    dark too, but it is thick and curved, so the confluent mask is taken
    out first and only segments spanning most of the dish are kept. On
    these 20 dishes that gives 6 to 10 segments on every sector plate
    and none at all on 9 of the 10 streak plates.
    """
    x, y, r = plate
    lum = np.asarray(Image.fromarray(rgb).convert("L")).astype(float)
    dark = (lum < background - DIVIDER_DARK) & inside & (confluent == False)

    # The Hough line transform samples at random, so without a fixed
    # seed the same photograph gives a slightly different set of lines
    # each run, and therefore a different colony count. Pin it.
    segments = probabilistic_hough_line(
        dark, threshold=10, line_length=int(DIVIDER_LENGTH * 2 * r),
        line_gap=6, rng=np.random.default_rng(0))

    mask = np.zeros(background.shape, dtype=bool)
    angles = []
    for (c0, r0), (c1, r1) in segments:
        rows, cols = line(int(r0), int(c0), int(r1), int(c1))
        keep = ((rows >= 0) & (rows < mask.shape[0])
                & (cols >= 0) & (cols < mask.shape[1]))
        mask[rows[keep], cols[keep]] = True
        angles.append(round(float(np.rad2deg(np.arctan2(r1 - r0, c1 - c0)) % 180), 1))

    if len(segments) == 0:
        return mask, []
    grow = max(1, int(round(DIVIDER_MM / mm_per_px)))
    return binary_dilation(mask, disk(grow)), sorted(angles)


def streak_zone(mask, mm_per_px):
    """Where the confluent growth is, plus the margin a picker needs.

    A brightness threshold does not return a solid streak. It returns a
    streak with holes and ragged edges, which breaks into fragments,
    and a small round fragment of a streak looks exactly like a colony
    to anything measuring size and roundness. That was the first
    version's main failure: it ringed the streaks.

    So the streak is rebuilt before anything is classified. Closing
    bridges the threshold's gaps, the large components that result are
    the confluent growth, and the zone is those components widened by
    the clearance a loop needs. Nothing inside it can be picked.
    """
    closed = binary_closing(mask, disk(max(1, int(round(CLOSE_MM / mm_per_px)))))
    labelled = label(closed)
    zone = np.zeros_like(mask, dtype=bool)
    for region in regionprops(labelled):
        if region.area * mm_per_px ** 2 >= STREAK_MM2:
            zone[labelled == region.label] = True
    return binary_dilation(zone, disk(max(1, int(round(CLEARANCE_MM / mm_per_px)))))


def find_colonies(mask, confluent, inside, mm_per_px, ratio=None,
                  dividers=None, blue_minus_green=None):
    """Pickable colonies: small, round, alone, and off the streak.

    Being small and round is not enough, because a piece of a streak is
    both. The colony also has to sit outside the confluent growth and
    its clearance margin.
    """
    # The streak zone is built from the confluent mask alone. Building
    # it from everything would let a dense patch of separate colonies
    # merge into something that reads as a streak.
    off_streak = streak_zone(confluent, mm_per_px) == False
    labelled = label(mask)
    found = []
    rejected = {"size": 0, "shape": 0, "crowded": 0, "on_streak": 0,
                "on_divider": 0, "ink": 0, "too_small_to_judge": 0}
    # Every candidate and its fate, so the cuts can be looked at rather
    # than trusted. Tuning thresholds without seeing what they discard
    # is how the earlier versions went wrong.
    considered = []
    clearance_px = CLEARANCE_MM / mm_per_px

    for region in regionprops(labelled):
        area_mm2 = region.area * mm_per_px ** 2
        diameter_mm = 2.0 * np.sqrt(area_mm2 / np.pi)
        y_c, x_c = region.centroid
        if diameter_mm < MIN_COLONY_MM or diameter_mm > MAX_COLONY_MM:
            rejected["size"] = rejected["size"] + 1
            considered.append((y_c, x_c, diameter_mm, "size"))
            continue
        # Roundness from the perimeter. A streak fragment of the same
        # area has a far longer edge.
        if region.perimeter == 0:
            continue
        # Below a certain size the perimeter estimate stops meaning
        # anything and roundness climbs above 1, which is geometrically
        # impossible: a 2 by 2 blob scores above 6. So the shape test
        # cannot be applied to the smallest blobs, and anything it
        # cannot judge is not reported as a colony.
        #
        # This is a size floor rather than a shape test, so it is named
        # separately instead of being counted as a shape rejection.
        # Calling it a shape rejection hid what was actually happening.
        if region.area < MIN_SHAPE_PX:
            rejected["too_small_to_judge"] = (
                rejected["too_small_to_judge"] + 1)
            considered.append((y_c, x_c, diameter_mm, "too_small_to_judge"))
            continue
        roundness = 4.0 * np.pi * region.area / (region.perimeter ** 2)
        if roundness < MIN_ROUNDNESS:
            rejected["shape"] = rejected["shape"] + 1
            considered.append((y_c, x_c, diameter_mm, "shape"))
            continue

        y0, x0 = region.centroid
        if dividers is not None and dividers[int(round(y0)),
                                              int(round(x0))] == True:
            rejected["on_divider"] = rejected["on_divider"] + 1
            considered.append((y0, x0, diameter_mm, "on_divider"))
            continue
        if off_streak[int(round(y0)), int(round(x0))] == False:
            rejected["on_streak"] = rejected["on_streak"] + 1
            considered.append((y0, x0, diameter_mm, "on_streak"))
            continue

        # Clearance: grow a ring around the colony and ask whether any
        # other growth sits inside it.
        rr = int(np.ceil(np.sqrt(region.area / np.pi) + clearance_px)) + 2
        top, bottom = max(0, int(y0) - rr), min(mask.shape[0], int(y0) + rr + 1)
        left, right = max(0, int(x0) - rr), min(mask.shape[1], int(x0) + rr + 1)
        window = labelled[top:bottom, left:right]
        others = (window > 0) & (window != region.label)
        if others.any() == True:
            ys, xs = np.nonzero(others)
            d = np.sqrt((ys + top - y0) ** 2 + (xs + left - x0) ** 2)
            gap_mm = (d.min() - np.sqrt(region.area / np.pi)) * mm_per_px
            if gap_mm < CLEARANCE_MM:
                rejected["crowded"] = rejected["crowded"] + 1
                considered.append((y0, x0, diameter_mm, "crowded"))
                continue
        else:
            # Nothing else is inside the search window, so the gap is at
            # least the window's reach. The distance transform cannot be
            # read at the centroid here: it measures distance to the
            # nearest growth pixel, and the centroid sits inside the
            # colony's own pixels, so it always returns zero. That made
            # the most isolated colonies report a clearance of 0.00 and
            # sort last under a "best first" key that ranks on clearance.
            gap_mm = float((rr - np.sqrt(region.area / np.pi)) * mm_per_px)

        if blue_minus_green is not None:
            bmg = float(np.median(blue_minus_green[region.coords[:, 0],
                                                   region.coords[:, 1]]))
            if bmg > BLUE_MINUS_GREEN_MAX:
                rejected["ink"] = rejected["ink"] + 1
                considered.append((y0, x0, diameter_mm, "ink"))
                continue
        own_ratio = None
        if ratio is not None:
            own_ratio = float(np.median(ratio[region.coords[:, 0],
                                              region.coords[:, 1]]))
        found.append({
            "green_ratio": None if own_ratio is None else round(own_ratio, 2),
            "row": float(y0), "col": float(x0),
            "diameter_mm": round(float(diameter_mm), 2),
            "roundness": round(float(roundness), 2),
            "clearance_mm": round(float(min(gap_mm, 9.9)), 2),
            "area_px": int(region.area),
        })

        considered.append((y0, x0, diameter_mm, "kept"))

    found.sort(key=lambda c: (-c["clearance_mm"], -c["diameter_mm"]))
    return found, rejected, considered


def analyse(path, expected=None):
    rgb = np.asarray(Image.open(path).convert("RGB"))
    plates = find_plates(rgb, expected)
    ruler_mm_per_px, ruler = ruler_scale(rgb)
    results = []
    for i, plate in enumerate(plates, start=1):
        x, y, r = plate
        if ruler_mm_per_px is not None:
            mm_per_px = ruler_mm_per_px
            scale_from = "ruler"
        else:
            # No ruler in this picture, so fall back to assuming the dish
            # diameter. Every size then rests on that assumption.
            mm_per_px = DISH_MM / (2.0 * r)
            scale_from = "assumed %.0f mm dish" % DISH_MM
        mask, inside, confluent = growth_mask(rgb, plate)
        divider_mask, divider_angles = sector_lines(
            rgb, plate, local_background(rgb, inside), inside, confluent,
            mm_per_px)
        colonies, rejected, considered = find_colonies(
            mask, confluent, inside, mm_per_px, ratio=green_ratio(rgb),
            dividers=divider_mask,
            blue_minus_green=(rgb[..., 2].astype(float)
                              - rgb[..., 1].astype(float)))
        results.append({
            "plate": i, "center": [x, y], "radius_px": r,
            "mm_per_px": round(mm_per_px, 4),
            "scale_from": scale_from,
            "ruler": ruler,
            "dish_mm_measured": (None if ruler_mm_per_px is None
                                 else round(2.0 * r * mm_per_px, 1)),
            "divider_angles": divider_angles,
            "growth_coverage": round(float(mask.sum() / inside.sum()), 4),
            "colonies": colonies, "rejected": rejected,
            "considered": [{"row": float(a), "col": float(b),
                            "diameter_mm": round(float(c), 2), "fate": d}
                           for a, b, c, d in considered],
        })
    return rgb, results


def annotate(rgb, results, out_path):
    """Draw what was found, so it can be checked by eye."""
    image = Image.fromarray(rgb).convert("RGB")
    draw = ImageDraw.Draw(image)
    for plate in results:
        x, y = plate["center"]
        r = plate["radius_px"]
        draw.ellipse([x - r, y - r, x + r, y + r], outline=(255, 170, 0), width=4)
        draw.text((x - r + 8, y - r + 8), "plate %d: %d pickable, %.0f%% growth"
                  % (plate["plate"], len(plate["colonies"]),
                     100 * plate["growth_coverage"]), fill=(255, 170, 0))
        for rank, c in enumerate(plate["colonies"][:25], start=1):
            cx, cy = c["col"], c["row"]
            ring = max(10, int(c["diameter_mm"] / plate["mm_per_px"]))
            draw.ellipse([cx - ring, cy - ring, cx + ring, cy + ring],
                         outline=(255, 40, 40), width=3)
            draw.text((cx + ring + 3, cy - 7), str(rank), fill=(255, 40, 40))
    image.save(out_path)


FATE_COLOUR = {"kept": (40, 220, 90), "crowded": (255, 150, 0),
               "on_divider": (255, 255, 0), "ink": (180, 0, 255),
               "shape": (80, 160, 255), "size": (160, 160, 160),
               "on_streak": (255, 60, 200),
               "too_small_to_judge": (120, 120, 60)}


def annotate_debug(rgb, results, out_path):
    """Every candidate, coloured by what happened to it."""
    image = Image.fromarray(rgb).convert("RGB")
    draw = ImageDraw.Draw(image)
    for plate in results:
        x, y = plate["center"]
        r = plate["radius_px"]
        draw.ellipse([x - r, y - r, x + r, y + r], outline=(255, 170, 0), width=3)
        for c in plate["considered"]:
            cx, cy = c["col"], c["row"]
            colour = FATE_COLOUR.get(c["fate"], (255, 255, 255))
            ring = 9 if c["fate"] == "kept" else 6
            draw.ellipse([cx - ring, cy - ring, cx + ring, cy + ring],
                         outline=colour, width=3 if c["fate"] == "kept" else 2)
    draw.text((20, 20), "green kept | orange too crowded | blue wrong shape | "
                        "grey too small or large | pink on streak",
              fill=(255, 255, 255))
    image.save(out_path)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("images", nargs="+")
    p.add_argument("--out", default="annotated")
    p.add_argument("--debug", action="store_true",
                   help="draw every candidate and why it was kept or dropped")
    p.add_argument("--plates", type=int, default=None,
                   help="how many dishes are on the sheet")
    a = p.parse_args()

    out = pathlib.Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    everything = {}
    for path in a.images:
        rgb, results = analyse(path, a.plates)
        name = pathlib.Path(path).stem
        annotate(rgb, results, str(out / ("%s_found.png" % name)))
        if a.debug == True:
            annotate_debug(rgb, results, str(out / ("%s_debug.png" % name)))
        everything[name] = results
        total = sum(len(r["colonies"]) for r in results)
        print("%s: %d plates, %d pickable colonies" % (name, len(results), total))
        for r in results:
            print("   plate %d  r=%dpx  %.3f mm/px  growth %4.1f%%  "
                  "pickable %2d  (rejected: %d size, %d shape, %d crowded, "
                  "%d on streak)"
                  % (r["plate"], r["radius_px"], r["mm_per_px"],
                     100 * r["growth_coverage"], len(r["colonies"]),
                     r["rejected"]["size"], r["rejected"]["shape"],
                     r["rejected"]["crowded"], r["rejected"]["on_streak"]))
    with open(out / "colonies.json", "w") as f:
        json.dump(everything, f, indent=2)


if __name__ == "__main__":
    main()
