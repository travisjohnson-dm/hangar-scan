# Hangar Scan Challenge: how the entry works

*Planning whiteboard snapshot. Matches commit `fb1e119`.*

**The challenge:** robots must find an unknown object in a hangar, scan every surface and return one stitched binary PLY in one world frame, with no human input.

- **Entry:** one Boston Dynamics Spot and the hangar's own crane, each carrying a Leica RTC500 laser scanner. That's 4 of the 20 allowed sensors.
- **Positions:** each scan is matched to the known hangar model. A Leica AT960-LR tracker checks them independently and rates each run Verified, Degraded or Unverified.
- **Latest live 787 run:**
  - 96.1% covered within 3 mm and 99.1% within 100 mm.
  - 0.42 mm RMS, 61 simulated minutes, no collisions.
  - Rated Verified.
- **Bill of materials:** $374,962, range $314,915 to $501,709 ([BOM.pdf](BOM.pdf)).
- **Score weights:** coverage 30%, creative hardware 25%, time to full scan 20%, presentation 15%, output quality 10%. Cost-effectiveness also counts.

## The wall

The robot code never reads the object STL or true poses. `tests/test_wall.py` fails the build if it does. `runner/` is the only code that talks to both sides.

| Sim side (`sim/`, knows the truth) | Robot side (`pipeline/`, the robots' software) |
|---|---|
| Loads the object STL | Opens only the hangar model, as its map |
| Moves robots within real limits | Plans stations and paths |
| Makes noisy scans, odometry and tracker readings | Finds each scan's position by hangar matching |
| Detects collisions | Refines and merges scans into the PLY |
| Scores the output | Never sees true poses or the object mesh |

## Live site

- **Hosting:** one Modal web app, with results stored in a private Cloudflare R2 bucket.
- **Live mode:** a running scan plays in 3D as it happens. The speed control fast-forwards up to the latest moment, and "Go to live" jumps straight there.
- **Background mode:** you can close the page. The run's link opens it later, with its PLY ready to download.
- **Scan machines:** each scan gets 8 CPU cores and at most 110 minutes. Up to 4 run at once, with a cap of 15 scans a day.
- **Queue limit:** a scan still queued after 8 hours is marked failed.
- **Privacy:** uploads are private. The shared list shows only the 2 sample runs (the 787 and a small test part).

## Hardware

| Setup | Spots | Sensors | Robots and sensors | 787 scan time | 787 coverage at 3 mm |
|---|--:|--:|--:|--:|--:|
| **A (chosen)** | 1 | 4 | $303,400 | 61 min | 96.1% |
| B | 3 | 8 | $576,400 | 58 min | 96.6% |
| C | 5 | 12 | $849,400 | 59 min | 97.1% |

**Why A:** four more Spots cost $546,000, save about 2 minutes and add 1 point of coverage. Repeat runs of setup A vary by more than that. The single crane scanner sets the pace, so more ground robots barely help.

## Milestones

- **Done:**
  - M1 to M7: repo and wall test, platforms, pipeline, viewer, real hardware and setup sweep, deploy, docs.
  - Fixes from the outside review.
- **Now:**
  - Submit before about 9 AM Pacific, Mon 21 Dec.
  - Then no redeploy for 120 hours.

## Risks and open questions

- **Scoring threshold:** the brief scores coverage at 3 mm, but the Results page reports it at 100 mm. We report both.
- **PLY size:** a 787 at 3 mm needs hundreds of millions of points. The live run's file was 3.4 GB.
- **Pace:** the crane scanner sets the scan time, so extra Spots barely help.
- **Hangar model:** if the hangar's surfaces sit 5 mm off its model, coverage falls to 73.7% at 3 mm. The tracker catches this and rates the run Degraded.
- **Retry shortcut:** when a scanner's first position match fails, the retry replaces it without comparing the two. This is disclosed in the write-up, not fixed.
