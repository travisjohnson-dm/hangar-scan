# Bill of materials

Hangar Scan, final configuration (fleet A). Prices in US dollars, checked 20 December 2026, before tax, shipping and service plans.

**Total of priced items: $327,238**, for 4 perception sensors out of the 20 allowed.

| Item | Qty | Unit price | Total | Notes |
|---|---:|---:|---:|---|
| [Leica RTC500](https://atgusa.com/wp-content/uploads/2026/07/Leica-RTC-specs.pdf) laser scanner package | 2 | $62,000 | $124,000 | The 3 mm sensor: 1.5 mm point accuracy at 10 m and 0.2 mm noise. At 5.5 kg it suits both a robot's back and a crane, upright or upside down. The RTC700 adds range we don't need. Price: [FLT Geosystems list price](https://secure.fltgeosystems.com/laser-scanners-3d/leica-rtc500-laser-scanner-package-lca6020225/), $61,999.99. |
| [Boston Dynamics Spot](https://bostondynamics.com/products/spot/) | 1 | $74,500 * | $74,500 | Walks under the belly and wings on its own, and carries up to 20.43 kg. Price is the [2020 list price](https://techcrunch.com/2020/06/16/now-any-us-business-can-buy-boston-dynamics-spot-robot-for-74500/). Today's price is by quote and may well be higher. |
| [Leica AT960-LR](https://www.fullbright.com.tw/Catalog_file/HM/Leica/Leica_AT960_FB.pdf) laser tracker | 1 | $74,900 | $74,900 | Checks the scanner positions by a separate method. It caught both faults we tested. One unit on the walkway is enough for a check. Price: [reseller listing](https://dotsurveying.com/laser-tracker) for an AT960. The listing doesn't name the LR version. |
| Stabilised scan head and crane controls | 1 | $30,000 * | $30,000 | Holds the overhead scanner still and lets our software drive the crane. No off-the-shelf product with a published price was found, so this is our allowance. |
| [Leica Red Ring Reflector 1.5"](https://shop.hexagonmi.com/na/en_US/USD/Catalog/Laser-Tracker/Reflectors/Red-Ring-Reflector-1-5%22/p/575784) | 6 | $3,973 | $23,838 | Three on each scanner mount, so the tracker can check position and direction. Passive, so not sensors. Price: manufacturer's shop. |
| Hangar bridge crane | 1 | $0 | $0 | Already in the hangar. Reaches the crown, wing tops and tail without a lift, a drone or extra structure. |
| **Total** | | | **$327,238** | |

\* Placeholder, not a current quote. Together these are $104,500, about a third of the total.

## Not priced

These need a quote or a site visit:

- A bracket for the RTC500 on Spot's rails. We haven't confirmed a supported one exists.
- A charging dock, so Spot can recharge without a person.
- A stand for the tracker, reflector holders, and an on-site computer and network.
- Installation, crane safety approval, calibration and training.

Computing costs about $0.40 for one aircraft on the hosted version, at Modal's listed rates (our estimate).

## Why this fleet

We ran three fleets at full resolution on the 787, a 30 m beam and a 2.5 m part. All prices in this table leave out the reflectors ($11,919 per scanner).

| Fleet | Spots | Sensors | Price | 787 scan time | 787 coverage at 3 mm |
|---|---:|---:|---:|---:|---:|
| **A (chosen)** | 1 | 4 | $303,400 | 61 min | 96.3% |
| B | 3 | 8 | $576,400 | 58 min | 96.6% |
| C | 5 | 12 | $849,400 | 59 min | 97.1% |

Four more Spots cost $546,000, save about 2 minutes and add 0.8 points of coverage. One aircraft scan to the next varies by more than that (61 to 67 minutes and 95.8 to 96.9% over three runs of fleet A). The single crane scanner sets the pace, so more ground robots barely help.

## What we left out

- **Drones.** This scanner has to stay still for one to three and a half minutes per scan. We judged a hovering drone unsuitable for that, and didn't simulate one.
- **Scanners made for robots**, such as the [Leica BLK ARC](https://shop.leica-geosystems.com/reality-capture/blk-arc/buy) on Spot. It is accurate to about 10 mm, and the target is 3 mm.
- **Target stands around the aircraft.** Every scan is located from the hangar itself, so nobody has to set anything up.
- **Boom lifts and handheld scanners.** They need people.
