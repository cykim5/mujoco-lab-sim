"""Compare colony selection by gemini-4-hydrogen against the detector.

This is step 6 of the project's next steps: put a vision model and the
hand-written detector in front of the same real plate and see whether
they choose the same colony.

There is no ground truth here. Nobody recorded which colonies were
picked, and the ones that were picked are gone from the plates. So this
does not measure which method is correct. It measures where two
independent methods agree and, more interestingly, where they do not.
A colony the model picks that the detector threw away is worth looking
at by hand, because one of the two is wrong and the disagreement says
where to look.

Two things are deliberately careful here.

The model is asked for bounding boxes, not points. The Hydrogen docs
state the box convention ([ymin, xmin, ymax, xmax] normalized to 0-1000)
but do not state a point convention; the [y, x] point format is
documented only for a different model, Robotics ER 2. Guessing the
point order would silently mirror every coordinate, so this asks for
the format the docs actually pin down.

Even then the axis order is checked rather than trusted. Colonies are
darker than agar, so reading the boxes the right way round should land
them on dark pixels and reading them flipped should not. check_axes
measures both and says which one the answers actually support.
"""

import argparse
import base64
import io
import json
import pathlib
import random

import numpy as np
from PIL import Image

import colony_finder as cf

MODEL = "gemini-4-hydrogen"

# How close a model pick has to be to a detector candidate before the two
# are called the same colony. A colony is well under a millimetre across,
# so 1.5 mm is generous enough to absorb box slop without joining up
# neighbours in a crowded field.
MATCH_MM = 1.5

# Padding around the dish in the crop. Some context helps the model see
# that it is looking at a plate, but too much invites it to pick colonies
# on the neighbouring dish.
PAD_MM = 4.0

PROMPT = """This is a photograph of one agar plate of cyanobacteria,
lit from below on a blue light box. The dark green marks are growth.
The long sweeping lines are streaks, which are not pickable. Single
round colonies sitting on their own in clear agar are pickable.

Find the single colonies that would be good to pick with a sterile
toothpick to subculture. A good one is round, clearly separated from
any streak and from other colonies, and big enough to touch.

Do not return streaks, handwriting on the lid, bubbles, dust, or marks
on the plastic.

Return at most %d of them, best first.
The box_2d should be [ymin, xmin, ymax, xmax] normalized to 0-1000."""


def dish_crop(rgb, plate, mm_per_px):
    """One dish, cut out of the sheet, plus where the cut started.

    The detector works on the whole sheet, so every colony it found is
    in sheet coordinates. The model sees only the crop. The offset
    returned here is what moves answers back into sheet coordinates so
    the two can be compared at all.
    """
    x, y, r = plate
    pad = PAD_MM / mm_per_px
    half = int(r + pad)
    x0 = max(0, int(x) - half)
    y0 = max(0, int(y) - half)
    x1 = min(rgb.shape[1], int(x) + half)
    y1 = min(rgb.shape[0], int(y) + half)
    return Image.fromarray(rgb[y0:y1, x0:x1]), x0, y0


def ask_model(image, n_picks, thinking="high"):
    """Send one dish to the model and return the boxes it chose."""
    from google import genai
    from pydantic import BaseModel

    class Colony(BaseModel):
        box_2d: list[int]
        label: str

    class Colonies(BaseModel):
        colonies: list[Colony]

    buffer = io.BytesIO()
    image.save(buffer, format="PNG")
    data = base64.b64encode(buffer.getvalue()).decode("utf-8")

    client = genai.Client()
    interaction = client.interactions.create(
        model=MODEL,
        input=[
            {"type": "text", "text": PROMPT % n_picks},
            {"type": "image", "data": data, "mime_type": "image/png"},
        ],
        generation_config={"thinking_level": thinking},
        response_format={"type": "text",
                         "mime_type": "application/json",
                         "schema": Colonies.model_json_schema()},
    )
    parsed = Colonies.model_validate_json(interaction.output_text)
    return [{"box_2d": c.box_2d, "label": c.label} for c in parsed.colonies]


def box_center(box, width, height, flipped=False):
    """Middle of a box, in crop pixels.

    The documented order is [ymin, xmin, ymax, xmax] over 0 to 1000.
    `flipped` reads it as [xmin, ymin, xmax, ymax] instead, which is
    only ever used to test whether the documented order is the one the
    answers actually support.
    """
    a, b, c, d = box
    if flipped == False:
        row = (a + c) / 2000.0 * height
        col = (b + d) / 2000.0 * width
    else:
        col = (a + c) / 2000.0 * width
        row = (b + d) / 2000.0 * height
    return col, row


def darkness_at(gray, col, row, radius=4):
    """How much darker than its surroundings a spot is.

    Colonies are darker than agar, so a correctly read box should sit on
    a negative number here and a misread one should sit near zero.
    """
    r0 = int(max(0, row - radius))
    r1 = int(min(gray.shape[0], row + radius + 1))
    c0 = int(max(0, col - radius))
    c1 = int(min(gray.shape[1], col + radius + 1))
    if r1 <= r0 or c1 <= c0:
        return 0.0
    spot = gray[r0:r1, c0:c1].mean()
    wide = 40
    R0 = int(max(0, row - wide))
    R1 = int(min(gray.shape[0], row + wide))
    C0 = int(max(0, col - wide))
    C1 = int(min(gray.shape[1], col + wide))
    return float(spot - np.median(gray[R0:R1, C0:C1]))


def check_axes(records):
    """Decide whether the documented axis order is the right one.

    Run over every pick from every dish. If reading the boxes as
    documented puts them on dark pixels and the flipped reading does
    not, the documented order is confirmed by the data instead of being
    taken on faith.
    """
    straight = [r["darkness"] for r in records]
    flipped = [r["darkness_flipped"] for r in records]
    if len(straight) == 0:
        return None
    return {
        "documented_order_darkness": round(float(np.mean(straight)), 1),
        "flipped_order_darkness": round(float(np.mean(flipped)), 1),
        "documented_order_confirmed":
            bool(np.mean(straight) < np.mean(flipped) - 2.0),
    }


def nearest_candidate(col, row, plate_result, x0, y0, mm_per_px):
    """The detector candidate closest to a model pick, and its fate.

    `considered` holds every blob the detector looked at, including the
    ones it threw out and why. That is what makes the comparison useful:
    a model pick can land on a colony the detector kept, on one it
    rejected for a stated reason, or on nothing the detector saw at all.
    """
    best = None
    for c in plate_result["considered"]:
        dx = (c["col"] - x0) - col
        dy = (c["row"] - y0) - row
        distance_mm = np.hypot(dx, dy) * mm_per_px
        if best is None or distance_mm < best[0]:
            best = (distance_mm, c)
    if best is None:
        return None, None
    if best[0] > MATCH_MM:
        return None, round(float(best[0]), 2)
    return best[1], round(float(best[0]), 2)


def fake_picks(plate_result, x0, y0, n_picks, rng):
    """Stand-in for the model, so the scoring can be tested without a key.

    It deliberately picks a mix: some colonies the detector kept, some it
    rejected, and some empty agar. That way every branch of the scoring
    gets exercised before any real money is spent on API calls.
    """
    pool = list(plate_result["considered"])
    rng.shuffle(pool)
    picks = []
    for c in pool[:n_picks]:
        col = c["col"] - x0 + rng.uniform(-3, 3)
        row = c["row"] - y0 + rng.uniform(-3, 3)
        picks.append((col, row, "fake " + c["fate"]))
    return picks


def load_picks(picks_file):
    """Picks made by some other model, keyed by sheet and dish.

    This exists so the scoring is not tied to one vendor. Anything that
    can look at a dish crop and return boxes in the documented order can
    be compared against the detector on equal terms, which matters
    because the interesting question is whether a vision model agrees
    with the detector, not whose vision model it is.
    """
    raw = json.loads(pathlib.Path(picks_file).read_text())
    table = {}
    for entry in raw:
        table[(entry["sheet"], entry["plate"])] = entry["colonies"]
    return table


def dish_counts(spec, paths):
    """How many dishes to look for on each sheet.

    This matters more than it looks. These sheets do not all hold the
    same number of dishes, and with no count at all find_plates adds
    large false circles in the gaps between the real ones, which shifts
    every dish number from the third onwards. Picks are keyed by dish
    number, so a wrong count here does not fail loudly: it silently
    scores each pick against a different dish, and the answer looks
    plausible. It cost a whole wrong result once, so the count is now
    explicit, recorded with the crops, and checked before scoring.
    """
    counts = {}
    if spec is None:
        return counts
    if "=" in spec:
        for part in spec.split(","):
            sheet, n = part.split("=")
            counts[sheet.strip()] = int(n)
    else:
        for path in paths:
            counts[pathlib.Path(path).stem] = int(spec)
    return counts


def run(paths, plates_spec, n_picks, use_fake, thinking, out_dir,
        picks_file=None, crops_only=False):
    supplied = None if picks_file is None else load_picks(picks_file)
    out = pathlib.Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    counts = dish_counts(plates_spec, paths)
    recorded = out / "dish_counts.json"

    # Scoring has to use the counts the crops were made with, or the dish
    # numbering drifts and every pick is compared to the wrong dish.
    if picks_file is not None and recorded.exists() == True:
        was = json.loads(recorded.read_text())
        for path in paths:
            sheet = pathlib.Path(path).stem
            if sheet in was and counts.get(sheet) != was[sheet]:
                raise SystemExit(
                    "%s was cropped at %d dishes but is being scored at %s. "
                    "Pass --plates %s=%d so the dish numbers line up."
                    % (sheet, was[sheet], counts.get(sheet), sheet, was[sheet]))

    rng = random.Random(1)
    records = []

    for path in paths:
        name = pathlib.Path(path).stem
        rgb, results = cf.analyse(path, counts.get(name))
        for plate_result in results:
            mm_per_px = plate_result["mm_per_px"]
            plate = (plate_result["center"][0], plate_result["center"][1],
                     plate_result["radius_px"])
            crop, x0, y0 = dish_crop(rgb, plate, mm_per_px)
            gray = np.asarray(crop.convert("L")).astype(float)
            w, h = crop.size

            crop.save(out / ("%s_plate%d.png" % (name, plate_result["plate"])))
            if crops_only == True:
                was = ({} if recorded.exists() == False
                       else json.loads(recorded.read_text()))
                was[name] = len(results)
                recorded.write_text(json.dumps(was, indent=1))
                continue

            if supplied is not None:
                boxes = supplied.get((name, plate_result["plate"]), [])
                picks = []
                for b in boxes:
                    col, row = box_center(b["box_2d"], w, h)
                    picks.append((col, row, b.get("label", "")))
            elif use_fake == True:
                picks = fake_picks(plate_result, x0, y0, n_picks, rng)
                boxes = [None] * len(picks)
            else:
                boxes = ask_model(crop, n_picks, thinking)
                picks = []
                for b in boxes:
                    col, row = box_center(b["box_2d"], w, h)
                    picks.append((col, row, b["label"]))

            for i, (col, row, label) in enumerate(picks):
                if boxes[i] is None:
                    dark = darkness_at(gray, col, row)
                    dark_flipped = dark
                else:
                    fcol, frow = box_center(boxes[i]["box_2d"], w, h, True)
                    dark = darkness_at(gray, col, row)
                    dark_flipped = darkness_at(gray, fcol, frow)
                match, distance = nearest_candidate(
                    col, row, plate_result, x0, y0, mm_per_px)
                records.append({
                    "sheet": name,
                    "plate": plate_result["plate"],
                    "rank": i + 1,
                    "label": label,
                    "col_in_crop": round(float(col), 1),
                    "row_in_crop": round(float(row), 1),
                    "darkness": dark,
                    "darkness_flipped": dark_flipped,
                    "distance_mm": distance,
                    "detector_fate": (None if match is None
                                      else match["fate"]),
                    "detector_diameter_mm": (None if match is None
                                             else match["diameter_mm"]),
                })

    name_of_picker = MODEL
    if use_fake == True:
        name_of_picker = "fake picker"
    if picks_file is not None:
        name_of_picker = pathlib.Path(picks_file).stem
    report = {"model": name_of_picker,
              "thinking_level": thinking,
              "match_mm": MATCH_MM,
              "axis_check": check_axes(records),
              "picks": records}
    (out / "gemini_vs_detector.json").write_text(json.dumps(report, indent=2))
    return report


def summarise(report):
    picks = report["picks"]
    if len(picks) == 0:
        print("no picks")
        return
    fates = {}
    for p in picks:
        key = p["detector_fate"]
        if key is None:
            key = "detector saw nothing there"
        fates[key] = fates.get(key, 0) + 1

    print("model: %s   picks: %d" % (report["model"], len(picks)))
    axis = report["axis_check"]
    if axis is not None:
        print()
        print("axis check (colonies are darker than agar, so lower is right):")
        print("  documented [ymin,xmin,ymax,xmax] : %+.1f"
              % axis["documented_order_darkness"])
        print("  flipped    [xmin,ymin,xmax,ymax] : %+.1f"
              % axis["flipped_order_darkness"])
        print("  documented order confirmed by the data: %s"
              % axis["documented_order_confirmed"])
    # How close the picks land to anything the detector saw at all.
    # This is separate from agreement on purpose. A model can have good
    # judgement about which colony is worth picking and still be bad at
    # saying where it is, and those two failures need different fixes:
    # one is a prompt problem, the other makes the output unusable for
    # driving an arm no matter how good the judgement was.
    near = [p["distance_mm"] for p in picks if p["distance_mm"] is not None]
    if len(near) > 0:
        near = np.array(near)
        print()
        print("localization, distance from each pick to the nearest blob "
              "the detector saw:")
        print("  median %.2f mm, worst %.2f mm" % (np.median(near), near.max()))
        print("  within 1 mm: %d of %d" % (int((near <= 1.0).sum()), len(near)))
        print("  (a colony is about 0.6 mm across, so a pick more than a "
              "millimetre out is not on the colony it meant)")
    print()
    print("where the model's picks landed:")
    for key in sorted(fates, key=lambda k: -fates[key]):
        share = 100.0 * fates[key] / len(picks)
        meaning = {
            "kept": "both agree this is pickable",
            "crowded": "detector rejected it: too close to a neighbour",
            "shape": "detector rejected it: not round enough",
            "size": "detector rejected it: outside the size window",
            "on_streak": "detector rejected it: sitting on a streak",
            "detector saw nothing there": "detector found no blob at all",
        }.get(key, key)
        print("  %4d  %5.1f%%  %s" % (fates[key], share, meaning))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("images", nargs="+")
    p.add_argument("--plates", default=None,
                   help="dishes per sheet: one number for all of them, "
                        "or per sheet as plate_2=6,plate_3=4")
    p.add_argument("--picks", type=int, default=5,
                   help="how many colonies to ask the model for")
    p.add_argument("--thinking", default="high",
                   choices=["low", "medium", "high", "xhigh"])
    p.add_argument("--fake", action="store_true",
                   help="score a stand-in picker, to test this without a key")
    p.add_argument("--picks-file",
                   help="score picks made elsewhere, e.g. by Claude")
    p.add_argument("--crops-only", action="store_true",
                   help="just write the dish crops, for blind review")
    p.add_argument("--out", default="gemini")
    a = p.parse_args()
    report = run(a.images, a.plates, a.picks, a.fake, a.thinking, a.out,
                 a.picks_file, a.crops_only)
    if a.crops_only == True:
        print("wrote dish crops to %s" % a.out)
        return
    summarise(report)


if __name__ == "__main__":
    main()
