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
boundary between faint colony and pen mark is still unresolved.
`BLUE_MINUS_GREEN_MAX` is the knob, and it is not validated. Separating
a faint colony from a pen mark is the next thing worth solving.

## What the two methods agree about, over all 20 dishes

Twenty fresh reviewers, one per dish, each saw only the dish crop and
the picking criteria, never the detector's output. They returned 31
picks in all.

**They point at the same objects, to well under a colony's width.**
28 of the 31 picks sit within a millimetre of a blob the detector
found: median 0.12 mm, worst case 4.40 mm, and only 3 picks landed
where the detector's blob stage produced nothing at all. A colony is
about 0.6 mm across, so these are the same objects, not near misses.
This was the opposite of what was expected, since a general vision
model is not spatially specialized and the risk was that it would judge
well and point badly.

**They almost never agree on whether to pick: 1 of 31.** Where the
picks land:

| what the detector thought | picks |
|---|---|
| too close to a neighbour | 11 |
| ink | 11 |
| outside the size window | 4 |
| no blob there at all | 3 |
| on a sector divider | 1 |
| **both agree this is pickable** | **1** |

Eleven picks falling on blobs the detector calls ink is the clearest
signal in the table, and it points straight at `BLUE_MINUS_GREEN_MAX`.
Either the cut is throwing away real colonies, or the reviewers are
picking pen marks. That one threshold decides a third of the
disagreement.

**Every sector plate came back empty.** On plate_4 and plate_5, the ten
sector plates, all twenty reviewers independently returned an empty
list, saying every green mark traced back to a continuous streak and
the only round dark features were the handwritten sector labels on the
lid. The detector reports colonies on those same dishes. All 31 picks
come from plate_2 and plate_3, the streak plates. That is the strongest
evidence here that what the detector still finds on sector plates is
not growth.

Several reviewers reached for a colour axis unprompted. One measured
pen and dust at a green minus blue of about -17 to -21 against growth
at -8 to -14 on the same dish, which is the same separation
`BLUE_MINUS_GREEN_MAX` is trying to make, found independently.

The axis-order check held: documented box order scored -15.4 against
-10.2 for the flipped reading, so the convention is confirmed by the
data rather than assumed. The margin is narrower over 31 picks than
over the pilot's five (-15.3 against -3.7), so it is worth re-checking
if the pick count grows again.

### The dish-numbering trap

Scoring these picks gave a completely different and much worse answer
once, and the cause is worth recording because it fails silently.

The sheets do not all hold the same number of dishes: plate_2 and
plate_4 have six, plate_3 and plate_5 have four. Run with no dish count
at all, `find_plates` fills the gaps between the real dishes with large
false circles, so it reports nine, six, nine and eight. The first two
dishes still line up, and every dish from the third onwards does not.

Picks are keyed by dish number. So a wrong count does not raise
anything. It scores each pick against a different dish and returns a
plausible-looking result: median 3.57 mm instead of 0.12 mm, and zero
agreement instead of one. Both answers look like findings. Only one is
about the dishes the reviewers actually saw.

`gemini_compare.py` now records the dish count next to the crops it
writes, and refuses to score picks against a different count rather
than quietly comparing the wrong dishes.

## Acting on it: finding the dividers as lines

The reviewers said the sector plates hold no pickable colonies at all.
The detector disagreed, so the seven it still reported on those plates
were cropped and looked at one by one. Five were sitting on black
sector-divider lines, one of them at the point where six lines meet.
Two were fragments of broken streaks.

That is the opposite of what the divider code was supposed to do, and
it was over-firing at the same time: 9 to 23 angles on dishes with six
dividers, and up to 17 on streak plates with none at all.

Both failures had one cause. The old test asked, for each angle out of
the estimated dish centre, whether that ray was mostly dark. A line
drawn slightly off centre follows no single ray, so real dividers were
missed, and a long streak lying near a radius read as a line, so false
ones were invented.

Finding the lines as lines fixes both at once. A Hough line detector
does not care where the centre is. Taking the confluent growth out
first and keeping only segments spanning at least 60% of the dish:

| | old radial scan | line detection |
|---|---|---|
| sector plates (6 dividers each) | 9 to 23 angles | 6 to 10 segments |
| streak plates (no dividers) | up to 17 angles | 0 on 9 of 10 dishes |
| colonies reported on sector plates | 7 | 2 |

plate_5 now reports nothing at all across its four dishes. The two that
remain, on plate_4, are the broken-streak fragments, at 1.73 mm and
2.24 mm with roundness 0.63 and 0.65 against a threshold of 0.55. They
could be removed by tightening that threshold, but that would be
fitting the detector to the reviewers' answer rather than to anything
measured, so they are left in and named here instead.

Two smaller fixes came out of the same pass:

The Hough transform samples at random, so the first version gave a
different colony count on each run of the same photograph. It is now
seeded.

Clearance was being read from a distance transform at the colony's own
centroid, which sits inside the colony's own pixels, so it always
returned zero. The effect was that the most isolated colonies, the ones
with no neighbour at all, reported a clearance of 0.00 and were sorted
last by a "best first" key that ranks on clearance. Exactly backwards.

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
