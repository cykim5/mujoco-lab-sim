# Real plate images

Peter's plates, photographed on a light box, four sheets, 20 dishes.

## What is in the pictures

Two sheets of streak plates (`plate_2`, `plate_3`) and two of six-sector
patch plates (`plate_4`, `plate_5`). Peter had already picked some
colonies before photographing, so these plates are mid-workflow rather
than fresh.

Every sheet has a ruler alongside. Plate diameter and the ruler agree on
about 7 px/mm, so the 90 mm dish assumption in `colony_finder.py` checks
out and sizes in millimetres mean something.

## What the detector has to deal with

Three things, each of which broke a version of the code.

**The light box casts blue over everything.** Hue is useless: bare agar
and cyanobacteria both read as cyan. Green relative to red works.

**Dense streak and single colonies are not the same colour.** Confluent
growth runs at a green to red ratio near 3.0. A single colony is small
and thin enough to be half agar and runs at about 1.32, against bare
agar at 1.22. One threshold cannot have both, so the detector uses the
ratio for confluent growth and local darkness plus a weak colour cut for
single colonies.

**The plates are written on.** Labels and sector lines cross the agar in
black marker. Marker is neutral at a ratio near 1.17, which is close to
the colony cut of 1.25. That margin is the weakest part of this and is
where the remaining false positives come from.

## What it reports

A colony counts as pickable when it is 0.4 to 2.5 mm across, round, and
has 1 mm of bare agar around it. The clearance is the part that matters
for a picker: a colony touching a streak has nowhere for the loop to go.

## Scale

Every photograph has a ruler laid beside the plates, so millimetres are
measured rather than assumed. The program fits the whole tick comb at
once on both the left and bottom edges and averages whichever edges
read cleanly, which lands between 6.0 and 6.7 px/mm depending on how
far away the camera was.

This replaced an earlier assumption that the dishes were 90 mm. The
assumption was right. A 90 mm dish and an American "100 x 15 mm" dish
are largely the same object under two regional names, and the usable
interior of both is about 90 mm, so there was never an eleven percent
fork to worry about. These are 90 mm plates.

Reading the radial profile outward from a plate confirms it. The agar
runs bright out to about 81 mm, the rim sits dark between 89 and 95 mm,
and past 97 mm the brightness jumps as you leave the dish for the
backing sheet. The circle detector locks onto the outer rim of the lid
at 93 mm, which is what a 90 mm dish's lid measures across.

The ruler is still worth using, just for a smaller reason than first
claimed. The assumed-dish scale was off by about 3.5 percent, not
eleven, because it was comparing a detected outer rim against a nominal
interior diameter. More usefully, the camera sat at a different
distance for each sheet, so one fixed scale was wrong for all of them
anyway. The ruler handles both without anyone having to know what the
dishes are.

## What the blind comparison found, and what it broke

Four Claude instances that had never seen this code, the detector, or
its output were each given one dish crop and the picking prompt. Three
of the four returned no colonies at all. The fourth, on a streak plate,
returned five.

The detector at that point was claiming 290 colonies over 20 dishes.
Two separate faults came out of the disagreement.

**Sector lines.** On the six-sector patch plates the detector was
ringing the black marker lines that divide the plate, piling up at the
centre where six of them converge. This is visible by eye once you look
and it is visible in the statistics: on streak plates 8 percent of
detections fall in the inner third of the dish, about the 11 percent
that area alone predicts, while on sector plates it was 31 percent.
`sector_lines` now finds those lines by geometry, since a divider is an
angle at which most of a radius is darker than the agar.

**Ink.** A blind reviewer pointed out that blue minus green separates
growth from pen under a blue light box, because cyanobacteria absorb
blue while black ink keeps the backlight's cast. Measured over whole
blobs, confluent growth ran -6 to 9.5 and the detector's kept colonies
ran 16 to 20, right where ink sits.

**That second measurement is not as strong as it looks, and the number
should not be trusted yet.** It compared thick streaks against small
blobs, and a small blob's pixels are mostly the agar around it, which
drags blue minus green upward whatever sits in the middle. Applying the
cut rejects the fifth reviewer's own five picks as well, and the two
reviewers were not consistent with each other: one called marks at 14
to 20 ink, the other picked marks at 18 to 22 as colonies.

How much it matters, measured over all 20 dishes:

| ink cut | colonies kept |
|---|---|
| none (sector line fix only) | 243 |
| blue minus green < 20 | 186 |
| blue minus green < 12 | 9 |

That is the whole argument in one table. A threshold nobody has
validated moves the answer by a factor of twenty, so quoting any single
number from this column as the colony count would be dressing up a
guess. The sector line fix, which is verified, accounts for the drop
from 290 to 243 on its own.

So the honest state is that the sector line fault is confirmed and
fixed, the count of 290 is definitely far too high, and the exact
boundary between faint colony and pen mark is unresolved at this image
quality. `BLUE_MINUS_GREEN_MAX` is the knob, and it is not validated.
This is the first thing in this project that the original uncompressed
photographs would actually settle.

## What the two methods agree about, over all 20 dishes

Twenty fresh reviewers, one per dish, each saw only the dish crop and
the picking criteria, never the detector's output. They returned 31
picks in all. Scoring those against the detector splits cleanly in two.

**They are often not even looking at the same object.** 19 of the 31
picks, 61%, landed where the detector's blob stage produced nothing at
all. On those the reviewer saw growth the detector never proposed as a
candidate, so there is no judgement to compare, only a miss on one side
or an invention on the other.

**Where both do see the same object, they place it to a fraction of a
millimetre.** The other 12 picks each sat within a millimetre of a blob
the detector found: median 0.17 mm, worst 0.87 mm. A colony is about
0.6 mm across, so those are the same object, not a near miss.

**They never agree on whether to pick it: 0 of 31.** All 12 of the
shared objects are ones the detector threw away. Seven as too crowded,
three as ink, one on a sector divider, one outside the size window. Not
one reviewer pick coincides with a colony the detector kept.

The disagreement is not spread evenly. Every one of the 12 shared
objects is on plate_2 or plate_3, the streak plates. On plate_4 and
plate_5, the ten sector plates, all twenty reviewers independently
returned an empty list, saying every green mark traced back to a
continuous streak and the only round dark features were the handwritten
sector labels on the lid. The detector reports colonies on those same
dishes. That is the sector-line and ink problem again, from the other
side, and it is the strongest evidence here that the remaining
detections on sector plates are not colonies.

Several reviewers reached for a colour axis unprompted. One measured
pen and dust at a green minus blue of about -17 to -21 against growth
at -8 to -14 on the same dish, which is the same separation
`BLUE_MINUS_GREEN_MAX` is trying to make, found independently.

The axis-order check held: documented box order scored -14.3 against
-10.9 for the flipped reading. Confirmed by the data, though by a
narrower margin over 31 picks than over the pilot's five, so it is
worth re-checking if the pick count grows again.

### A correction

An earlier version of this section reported localization as "median
0.06 mm, worst 0.11 mm, all five within a millimetre" on the pilot's
five picks, and called it the solid result of the comparison. That
figure is wrong. Re-running the same picks file against the detector at
every commit from `f89e1e1`, where the localization measurement was
introduced, through `ab10add` and HEAD gives median 3.95 mm and 0 of 5
within a millimetre, and the pre-fix detector from `4e1387a~1` gives
the identical number. No version of this code reproduces 0.06 mm, so
the error was in the reporting, not in a change to the detector.

The corrected claim is narrower and conditional: the two methods
localize a *shared* object to about 0.17 mm, but 61% of the time there
is no shared object, and they never agree on what to do with one.

## How it was checked

There is no ground truth: the colonies Peter already picked are gone
from the plates, so there is no list to score against. What can be
checked is whether the things it calls colonies are colonies.

Marker reads at a green to red ratio of about 1.17 and bare agar at
1.22, so anything kept at those values would be a false positive. Over
the 20 dishes, the 240 kept colonies have a median ratio of 1.34 and
**not one falls below 1.25**. The handwriting is rejected on shape
before the colour cut is even reached, which is visible in the debug
overlay as blue rings tracing the letters.

Sizes are the second check. The median colony is 0.64 mm across with
1.06 mm of clear agar around it, and the largest is 2.14 mm. Those are
the sizes cyanobacteria colonies actually are, which they would not be
if the detector were finding dust or pen strokes.

Run with `--debug` to get an overlay of every candidate coloured by
what happened to it: green kept, orange too crowded, blue wrong shape,
grey outside the size window, pink on a streak.

## Known gaps

- Recall is not measured, only precision. Nothing here says how many
  colonies were missed, and some faint ones are.
- A colony near a neighbour is rejected as crowded even when a person
  would still pick it. That cut is a choice, not a fact.
- The images are compressed copies from Slack, not the originals.
- Dust and bubbles are not distinguished from small colonies.


## Comparing against a vision model

`gemini_compare.py` puts `gemini-4-hydrogen` and the detector in front
of the same dish and records where they disagree. Each dish is cropped
out of the sheet, sent to the model, and the model's choices are mapped
back into sheet coordinates so the two can be compared colony by
colony.

Every model pick lands in one of three places, and the third is the
interesting one:

- on a colony the detector also kept, which is agreement
- on a blob the detector rejected, and the detector says why it did
- on nothing the detector saw at all, which is a miss worth looking at

Two deliberate choices. The model is asked for bounding boxes rather
than points, because the Hydrogen documentation states the box order
([ymin, xmin, ymax, xmax] over 0 to 1000) but documents the point order
only for a different model. And the axis order is checked rather than
trusted: colonies are darker than agar, so reading the boxes correctly
should put them on dark pixels and reading them flipped should not.
`axis_check` in the output reports both so a silent mirroring shows up
instead of quietly halving the agreement rate.

Run `--fake` to exercise the scoring with a stand-in picker and no API
key. The real run needs `GEMINI_API_KEY` set.

This measures agreement between two methods, not accuracy. There is no
ground truth to be accurate against.
