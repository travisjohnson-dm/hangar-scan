# Bill of materials

Hangar Scan, final configuration: 1 Spot, 1 crane scanner, 1 tracker. US dollars, checked 20 December 2026, before tax, shipping and service plans.

<div class="boxes">
<div class="box"><b>$374,962</b>Total estimate</div>
<div class="box"><b>$314,915 to $501,709</b>Range</div>
<div class="box"><b>15</b>Lines</div>
<div class="box"><b>9 lines, 39%</b>No public price ($148,000)</div>
</div>

4 perception sensors out of the 20 allowed: two RTC500 scanners, the AT960 tracker and Spot's built-in cameras.

## Ground system

| Item | Make and model | Qty | Unit price | Extended | Basis | Source | Notes |
|---|---|--:|--:|--:|---|---|---|
| Ground scanner | Leica RTC500 laser scanner package | 1 | $62,000<br><small>$52,700 to $71,300</small> | $62,000<br><small>$52,700 to $71,300</small> | Distributor | fltgeosystems.com | **Justification:** The 3 mm sensor: 1.5 mm point accuracy at 10 m and 0.2 mm noise. At 5.5 kg (6.2 kg with its two batteries) it fits Spot's payload and works upright or upside down. The RTC700 adds range we don't need.<br>**Price:** FLT Geosystems lists the package at $61,999.99. |
| Walking robot | Boston Dynamics Spot (base robot) | 1 | $74,500<br><small>$74,500 to $111,700</small> | $74,500<br><small>$74,500 to $111,700</small> | Quote required | techcrunch.com | **Justification:** Walks under the belly and wings on its own and carries up to 20.43 kg. Covers the sides, belly, engines and landing gear. Worth the cost: its 20.43 kg payload takes the RTC500 with its batteries (6.2 kg), and one is enough. Setups with 3 or 5 Spots cost $273,000 to $546,000 more and saved at most 3 minutes on the 787.<br>**Price:** $74,500 was the 2020 list price, and Boston Dynamics now sells by quote. The top of the range is a reseller's top Spot Enterprise package, which includes a dock. |
| Charging dock | Boston Dynamics Spot Dock | 1 | $20,000<br><small>$12,000 to $30,000</small> | $20,000<br><small>$12,000 to $30,000</small> | Estimate | bostondynamics.com | **Justification:** Lets Spot recharge with no person present. Worth the cost: without it a person must plug Spot in, which the no-human rule forbids. Spot averages 90 min per charge and the 787 left it at 63%, so a larger object or a second scan would need the dock.<br>**Price:** No public price; sold with Spot Enterprise. Our estimate. |
| **Subtotal** | | | | **$156,500<br><small>$139,200 to $213,000</small>** | | | |

## Crane system

| Item | Make and model | Qty | Unit price | Extended | Basis | Source | Notes |
|---|---|--:|--:|--:|---|---|---|
| Overhead scanner | Leica RTC500 laser scanner package | 1 | $62,000<br><small>$52,700 to $71,300</small> | $62,000<br><small>$52,700 to $71,300</small> | Distributor | fltgeosystems.com | **Justification:** The same scanner, mounted upside down under the crane, scans the crown, wing tops and tail. One scanner type means one noise model and one set of spares.<br>**Price:** FLT Geosystems lists the package at $61,999.99. |
| Scan head and crane controls | Custom sway-damped hoist head, plus a software interface to the crane's drives | 1 | $30,000<br><small>$20,000 to $60,000</small> | $30,000<br><small>$20,000 to $60,000</small> | Quote required | Our estimate | **Justification:** Holds the overhead scanner still for a scan of up to 3.5 minutes and lets our software move the bridge, trolley and hoist. Worth the cost: it reuses the hangar's crane to reach the crown (about 8 m) and tail (17 m), which Spot can't, for less than half the price of a second Spot. Boom lifts would need an operator.<br>**Price:** No off-the-shelf product with a published price was found. Our allowance; needs a crane integrator's quote. |
| **Subtotal** | | | | **$92,000<br><small>$72,700 to $131,300</small>** | | | |

## Tracker check

| Item | Make and model | Qty | Unit price | Extended | Basis | Source | Notes |
|---|---|--:|--:|--:|---|---|---|
| Laser tracker | Leica AT960-LR | 1 | $74,900<br><small>$63,665 to $86,135</small> | $74,900<br><small>$63,665 to $86,135</small> | Distributor | dotsurveying.com | **Justification:** Checks every scanner position by a separate method. It flagged the bad stations in both stress tests. One unit on the walkway is enough for a check. Cost: its 160 m reflector range covers the whole 80 x 72 m hangar from the walkway. The AT500 (about $41,500, same accuracy) would save $33,400 if its range proves enough; we couldn't confirm that.<br>**Price:** Reseller listing for a plain AT960. The listing doesn't name the LR version. |
| Reflectors | Leica Red Ring Reflector 1.5" | 6 | $3,973<br><small>$3,377 to $4,569</small> | $23,838<br><small>$20,262 to $27,414</small> | List | shop.hexagonmi.com | **Justification:** Three on each scanner mount, so the tracker can check position and direction. Passive targets, so not sensors. Worth the cost: one per mount would save $15,892, but a scanner that had turned without shifting would then go unnoticed.<br>**Price:** Hexagon's own web shop. |
| Reflector holders | Hexagon reflector holder 1.5", magnetic base (577104) | 6 | $131<br><small>$111 to $151</small> | $786<br><small>$666 to $906</small> | List | shop.hexagonmi.com | **Justification:** Fix each reflector to its scanner mount so it can't move between readings.<br>**Price:** 131 on a Hexagon shop page whose currency we couldn't confirm as US dollars. |
| Tracker stand | Hexagon AT28 aluminium tripod (575484) | 1 | $3,500<br><small>$2,500 to $5,000</small> | $3,500<br><small>$2,500 to $5,000</small> | Estimate | shop.hexagonmi.com | **Justification:** Holds the tracker on the perimeter walkway, 1.4 to 2.8 m tall, so it sees over the object.<br>**Price:** Listed for the AT960, but no price was shown. Our estimate. |
| **Subtotal** | | | | **$103,024<br><small>$87,093 to $119,455</small>** | | | |

## Compute and networking

| Item | Make and model | Qty | Unit price | Extended | Basis | Source | Notes |
|---|---|--:|--:|--:|---|---|---|
| On-site computer | Dell Pro Max Tower T2, Core Ultra 9 285, 64 GB | 1 | $3,438<br><small>$2,922 to $3,954</small> | $3,438<br><small>$2,922 to $3,954</small> | Distributor | monitors.com | **Justification:** Runs the planner, position matching and merging next to the robots. A 787 used about 6 GB of memory and 26 minutes on a laptop.<br>**Price:** Reseller price for this configuration. |
| Hangar network | 2 x Ubiquiti UniFi U7 Outdoor, PoE switch, UPS and cabling | 1 | $1,500<br><small>$1,000 to $2,500</small> | $1,500<br><small>$1,000 to $2,500</small> | Estimate | store.ui.com | **Justification:** Wi-Fi for Spot and both scanners across an 80 x 72 m hangar, with power backup for the computer.<br>**Price:** The access points are $199 each at Ubiquiti's store; the rest is our estimate. |
| **Subtotal** | | | | **$4,938<br><small>$3,922 to $6,454</small>** | | | |

## Safety and calibration

| Item | Make and model | Qty | Unit price | Extended | Basis | Source | Notes |
|---|---|--:|--:|--:|---|---|---|
| Calibration | Leica service checks for 2 x RTC500 and the AT960 | 1 | $6,000<br><small>$4,000 to $9,000</small> | $6,000<br><small>$4,000 to $9,000</small> | Estimate | Our estimate | **Justification:** The accuracy figures we simulate assume calibrated instruments, checked before first use.<br>**Price:** Service prices aren't published. Our estimate. |
| Floor safety kit | Barriers, signs and beacons for Spot's working area | 1 | $1,500<br><small>$1,000 to $2,500</small> | $1,500<br><small>$1,000 to $2,500</small> | Estimate | Our estimate | **Justification:** Keeps people out of the area while robots move. Spot's controller already has an emergency stop.<br>**Price:** Our estimate. |
| **Subtotal** | | | | **$7,500<br><small>$5,000 to $11,500</small>** | | | |

## Integration and fabrication

| Item | Make and model | Qty | Unit price | Extended | Basis | Source | Notes |
|---|---|--:|--:|--:|---|---|---|
| Spot scanner bracket | Machined aluminium plate on Spot's rails, with reflector holder points | 1 | $3,000<br><small>$2,000 to $5,000</small> | $3,000<br><small>$2,000 to $5,000</small> | Estimate | Our estimate | **Justification:** Mounts the RTC500 at 0.93 m total height. We haven't confirmed that a vendor-supported mount exists.<br>**Price:** Machine-shop estimate. |
| Installation and crane load test | Crane contractor: fit the scan head and proof-load test the rig | 1 | $8,000<br><small>$5,000 to $15,000</small> | $8,000<br><small>$5,000 to $15,000</small> | Estimate | Our estimate | **Justification:** A load hung under a working crane needs a test and sign-off before use.<br>**Price:** Our estimate; depends on the site and local rules. |
| **Subtotal** | | | | **$11,000<br><small>$7,000 to $20,000</small>** | | | |

## Grand total

| Group | Estimate | Low | High |
|---|--:|--:|--:|
| Ground system | $156,500 | $139,200 | $213,000 |
| Crane system | $92,000 | $72,700 | $131,300 |
| Tracker check | $103,024 | $87,093 | $119,455 |
| Compute and networking | $4,938 | $3,922 | $6,454 |
| Safety and calibration | $7,500 | $5,000 | $11,500 |
| Integration and fabrication | $11,000 | $7,000 | $20,000 |
| **Total** | **$374,962** | **$314,915** | **$501,709** |

**Excluded from the total:** the hangar's existing bridge crane, which carries the overhead scanner with no lift, drone or extra structure; the hangar itself; and hosted computing, about $0.40 per aircraft at Modal's listed rates.

## Assumptions and exclusions

**Scope.** Everything needed to scan an aircraft in a hangar that already has a bridge crane: robots, sensors, mounts, computer, network, safety items, calibration and installation. One system, bought new.

**How ranges were set.**

- A price from one list or distributor: plus or minus 15%.
- Quote required: the lowest figure we found, up to the highest likely configuration (Spot), or a crane integrator's likely span (scan head).
- Our estimates: a range for each line, wider where we found nothing to compare with.

**Technical assumptions.**

- Spot carries the RTC500 and its batteries (about 6.2 kg) within its 20.43 kg payload, on a bracket we have yet to source.
- Software can start RTC500 scans and read the AT960. Both have vendor developer kits, which we haven't tested.
- The crane's drives can take commands from software, and its scan head hangs within 0.5 mm (1 sigma) during a scan. No product publishes this figure.
- The hangar matches its model to about a millimetre. If not, scan the empty hangar first and use that as the model. The tracker flags stations when it doesn't.

**Left out.**

- Software: ours is open source, so there's no licence. Vendor software beyond what ships with the hardware is not included.
- Setup labour: about 80 hours at $150/hour, $12,000 (60 to 120 hours, $9,000 to $18,000). Covers commissioning, a first scan of the empty hangar and training.
- Tax, shipping, service plans, spares and insurance.
## What this hardware achieved

The live site scanned the Boeing 787-10 in 61 simulated minutes, with full resolution and no collisions.

| Measure | Result |
|---|---|
| Coverage within 3 mm | 96.1% |
| Coverage within 100 mm | 99.1% |
| RMS error | 0.42 mm |
| Points | 261 million (3.4 GB PLY) |
| Closest approach to the aircraft | Spot 0.24 m, crane scan head 1.04 m |
| Closest approach between robots | 10.0 m |

| Aircraft region | Share of surface | Within 3 mm | Within 100 mm |
|---|--:|--:|--:|
| Fuselage | 44.8% | 98.4% | 99.8% |
| Wings | 27.0% | 97.3% | 100.0% |
| Nose | 9.4% | 95.0% | 98.3% |
| Engines | 8.4% | 87.1% | 94.6% |
| Tail | 7.9% | 98.6% | 100.0% |
| Landing gear | 2.5% | 67.5% | 93.2% |

Regions are boxes measured on the sample aircraft, for this table only; the robots never see them. Clearances are measured to the collision shapes that enclose each robot, so the real gaps are at least this large. The crane scan head came no closer than 2.4 m to the hangar structure.

## Why this fleet

We ran three fleets at full resolution on the 787, a 30 m beam and a 2.5 m part. Prices here are the robots and sensors only.

| Fleet | Spots | Sensors | Robots and sensors | 787 scan time | 787 coverage at 3 mm |
|---|--:|--:|--:|--:|--:|
| **A (chosen)** | 1 | 4 | $303,400 | 61 min | 96.1% |
| B | 3 | 8 | $576,400 | 58 min | 96.6% |
| C | 5 | 12 | $849,400 | 59 min | 97.1% |

Four more Spots cost $546,000, save about 2 minutes and add 1 point of coverage. Repeat runs of fleet A vary by more than that (61 to 67 minutes and 95.8 to 96.9% over three runs). The single crane scanner sets the pace, so more ground robots barely help. The fleet A row is the live-site run; B and C are one run each from the comparison.

**Considered and left out:** drones, because this scanner must stay still for up to 3.5 minutes per scan; scanners made for robots, such as the Leica BLK ARC, which is accurate to about 10 mm against a 3 mm target; target stands around the aircraft, because every scan is located from the hangar itself; boom lifts and handheld scanners, because they need people.

<div style="break-before: page"></div>

## System write-up

**Architecture.** The simulator knows the truth and the robot software doesn't. `sim/` loads the object STL, moves the robots within their published limits, makes noisy measurements, detects collisions and scores the result. `pipeline/` is the robot software: it receives measurements and sends commands, and the only model it may open is the hangar. `runner/` passes plain messages between the two (scan points, odometry, tracker readings, command results). A test fails if `pipeline/` imports the simulator, opens any mesh but the hangar or touches true poses. Every output point is a simulated measurement. The live site runs the same code on Modal and stores results in Cloudflare R2. It has two modes. In live mode a running scan plays in 3D as it happens, with a speed control (1x to 300x) that fast-forwards up to the latest moment. In background mode you can close the page: the browser that started the run keeps it in its run list, and the page's address opens it anywhere, to play back and download the PLY when it finishes. Uploaded objects stay private: the shared list shows only sample runs, and other runs open only from their own unguessable link. Each run's report also says Verified, Degraded or Unverified, from the tracker check.

**Scan strategy.** Both robots start with a quick 30-second scan. Whatever isn't hangar is the object, and the crane then takes up to three quick looks from above. The software keeps a map of the object's surface as small patches, each with an estimate of how much still lacks a point within 3 mm. Because surfaces are closed, it puts guessed patches wherever the known surface stops, which sends a robot round to look. For every place a robot could go, it predicts how much missing surface a scan would capture, allowing for distance, angle and what blocks the view, and picks the station and scan setting that add the most surface per second, counting travel. Spot walks only where scans showed clear floor and charges below 20% battery. The crane lifts over the object between stations. The job ends when no station would add more than 0.25% of the surface. Nothing is tuned to the aircraft: the same settings scanned a 30 m beam and a 2.5 m part to over 99%.

**Position estimation.** Odometry gives a rough position that drifts. Each scan also captures the walls, roof and floor, so the software matches those to the published hangar model. It thins the scan to one point per 25 cm, pairs points with the nearest hangar surface within a limit that tightens from 1.5 m to 1 cm (so object points drop out), and solves for position, direction and the scanner's range offset. A result is rejected if too few points fit or any direction is poorly held, and the robot then scans again rather than guess. Over three 787 runs this left object points 10 m away 0.03 mm out at a typical station and 0.28 mm at the worst. Separately, the AT960 measures three reflectors on each scanner mount. Its readings are compared with the matched positions but never used to change them. They agreed within 1.3 mm in normal runs, and the tracker flagged the bad stations when we made the crane sway or moved the hangar's surfaces 5 mm off the model.

**Registration and merging.** Where scans overlap on the object, a second step can adjust all stations together in one least-squares problem, each held near its hangar position so a smooth fuselage can't let scans slide. A quarter of the overlap is held back as a test, and the change is kept only if those points agree clearly better and no station moves further than allowed. On a hangar that matches its model the stations already agree within about 0.3 mm, so this step correctly leaves them alone. Merging never holds the 260 million points in memory. It drops hangar points, points over 13 m away and steep grazing hits, places each scan with its final position and range offset, writes 1 m slices to disk, keeps the lowest-error point in each 2.5 mm cube, and writes one binary PLY in the hangar's world frame, with each point tagged by the robot that measured it.
