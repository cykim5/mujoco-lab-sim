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

## Known gaps

- No ground truth. Nobody recorded which colonies were picked, so these
  counts can be checked by eye and not scored.
- The images are compressed copies from Slack, not the originals.
- Dust and bubbles are not distinguished from small colonies.
