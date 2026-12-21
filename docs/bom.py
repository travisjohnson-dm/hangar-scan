"""Writes docs/bom.md from the line items below, so every total and range is computed.

    uv run python docs/bom.py && uv run --with markdown python docs/build.py
"""

from pathlib import Path

DOCS = Path(__file__).resolve().parent
ONE_SELLER = 0.15  # a single seller's price: +/- 15%

# group, item, make and model, qty, unit, (low, high) or None for +/- 15%, basis, source, justification, price note
LINES = [
    ("Ground system", "Ground scanner", "Leica RTC500 laser scanner package", 1, 62_000, None, "Distributor", "fltgeosystems.com",
     "The 3 mm sensor: 1.5 mm point accuracy at 10 m and 0.2 mm noise. At 5.5 kg (6.2 kg with its two batteries) it fits Spot's payload and works upright or upside down. The RTC700 adds range we don't need.",
     "FLT Geosystems lists the package at $61,999.99."),
    ("Ground system", "Walking robot", "Boston Dynamics Spot (base robot)", 1, 74_500, (74_500, 111_700), "Quote required", "techcrunch.com",
     "Walks under the belly and wings on its own and carries up to 20.43 kg. Covers the sides, belly, engines and landing gear. Worth the cost: its 20.43 kg payload takes the RTC500 with its batteries (6.2 kg), and one is enough. Setups with 3 or 5 Spots cost $273,000 to $546,000 more and saved at most 3 minutes on the 787.",
     "$74,500 was the 2020 list price, and Boston Dynamics now sells by quote. The top of the range is a reseller's top Spot Enterprise package, which includes a dock."),
    ("Ground system", "Charging dock", "Boston Dynamics Spot Dock", 1, 20_000, (12_000, 30_000), "Estimate", "bostondynamics.com",
     "Lets Spot recharge with no person present. Worth the cost: without it a person must plug Spot in, which the no-human rule forbids. Spot averages 90 min per charge and the 787 left it at 63%, so a larger object or a second scan would need the dock.",
     "No public price; sold with Spot Enterprise. Our estimate."),
    ("Crane system", "Overhead scanner", "Leica RTC500 laser scanner package", 1, 62_000, None, "Distributor", "fltgeosystems.com",
     "The same scanner, mounted upside down under the crane, scans the crown, wing tops and tail. One scanner type means one noise model and one set of spares.",
     "FLT Geosystems lists the package at $61,999.99."),
    ("Crane system", "Scan head and crane controls", "Custom sway-damped hoist head, plus a software interface to the crane's drives", 1, 30_000, (20_000, 60_000), "Quote required", "",
     "Holds the overhead scanner still for a scan of up to 3.5 minutes and lets our software move the bridge, trolley and hoist. Worth the cost: it reuses the hangar's crane to reach the crown (about 8 m) and tail (17 m), which Spot can't, for less than half the price of a second Spot. Boom lifts would need an operator.",
     "No off-the-shelf product with a published price was found. Our allowance; needs a crane integrator's quote."),
    ("Tracker check", "Laser tracker", "Leica AT960-LR", 1, 74_900, None, "Distributor", "dotsurveying.com",
     "Checks every scanner position by a separate method. It flagged the bad stations in both stress tests. One unit on the walkway is enough for a check. Cost: its 160 m reflector range covers the whole 80 x 72 m hangar from the walkway. The AT500 (about $41,500, same accuracy) would save $33,400 if its range proves enough; we couldn't confirm that.",
     "Reseller listing for a plain AT960. The listing doesn't name the LR version."),
    ("Tracker check", "Reflectors", "Leica Red Ring Reflector 1.5\"", 6, 3_973, None, "List", "shop.hexagonmi.com",
     "Three on each scanner mount, so the tracker can check position and direction. Passive targets, so not sensors. Worth the cost: one per mount would save $15,892, but a scanner that had turned without shifting would then go unnoticed.",
     "Hexagon's own web shop."),
    ("Tracker check", "Reflector holders", "Hexagon reflector holder 1.5\", magnetic base (577104)", 6, 131, None, "List", "shop.hexagonmi.com",
     "Fix each reflector to its scanner mount so it can't move between readings.",
     "131 on a Hexagon shop page whose currency we couldn't confirm as US dollars."),
    ("Tracker check", "Tracker stand", "Hexagon AT28 aluminium tripod (575484)", 1, 3_500, (2_500, 5_000), "Estimate", "shop.hexagonmi.com",
     "Holds the tracker on the perimeter walkway, 1.4 to 2.8 m tall, so it sees over the object.",
     "Listed for the AT960, but no price was shown. Our estimate."),
    ("Compute and networking", "On-site computer", "Dell Pro Max Tower T2, Core Ultra 9 285, 64 GB", 1, 3_438, None, "Distributor", "monitors.com",
     "Runs the planner, position matching and merging next to the robots. A 787 used about 6 GB of memory and 26 minutes on a laptop.",
     "Reseller price for this configuration."),
    ("Compute and networking", "Hangar network", "2 x Ubiquiti UniFi U7 Outdoor, PoE switch, UPS and cabling", 1, 1_500, (1_000, 2_500), "Estimate", "store.ui.com",
     "Wi-Fi for Spot and both scanners across an 80 x 72 m hangar, with power backup for the computer.",
     "The access points are $199 each at Ubiquiti's store; the rest is our estimate."),
    ("Safety and calibration", "Calibration", "Leica service checks for 2 x RTC500 and the AT960", 1, 6_000, (4_000, 9_000), "Estimate", "",
     "The accuracy figures we simulate assume calibrated instruments, checked before first use.",
     "Service prices aren't published. Our estimate."),
    ("Safety and calibration", "Floor safety kit", "Barriers, signs and beacons for Spot's working area", 1, 1_500, (1_000, 2_500), "Estimate", "",
     "Keeps people out of the area while robots move. Spot's controller already has an emergency stop.",
     "Our estimate."),
    ("Integration and fabrication", "Spot scanner bracket", "Machined aluminium plate on Spot's rails, with reflector holder points", 1, 3_000, (2_000, 5_000), "Estimate", "",
     "Mounts the RTC500 at 0.93 m total height. We haven't confirmed that a vendor-supported mount exists.",
     "Machine-shop estimate."),
    ("Integration and fabrication", "Installation and crane load test", "Crane contractor: fit the scan head and proof-load test the rig", 1, 8_000, (5_000, 15_000), "Estimate", "",
     "A load hung under a working crane needs a test and sign-off before use.",
     "Our estimate; depends on the site and local rules."),
]
GROUPS = list(dict.fromkeys(line[0] for line in LINES))
LABOUR_HOURS, LABOUR_RATE, LABOUR_RANGE = 80, 150, (60, 120)


def span(unit, rng):
    return rng if rng else (round(unit * (1 - ONE_SELLER)), round(unit * (1 + ONE_SELLER)))


def money(v):
    return f"${v:,.0f}"


def cell(v, lo, hi):
    return f"{money(v)}<br><small>{money(lo)} to {money(hi)}</small>"


rows = []
for g, item, model, qty, unit, rng, basis, source, why, price in LINES:
    lo, hi = span(unit, rng)
    rows.append(dict(group=g, item=item, model=model, qty=qty, unit=unit, lo=lo, hi=hi, basis=basis,
                     source=source or "Our estimate", why=why, price=price,
                     ext=qty * unit, ext_lo=qty * lo, ext_hi=qty * hi))
total = sum(r["ext"] for r in rows)
low, high = sum(r["ext_lo"] for r in rows), sum(r["ext_hi"] for r in rows)
unpriced = [r for r in rows if r["basis"] in ("Estimate", "Quote required")]
unpriced_value = sum(r["ext"] for r in unpriced)

out = ["# Bill of materials", "",
       "Hangar Scan, final configuration: 1 Spot, 1 crane scanner, 1 tracker. US dollars, checked 20 December 2026, before tax, shipping and service plans.", "",
       '<div class="boxes">',
       f'<div class="box"><b>{money(total)}</b>Total estimate</div>',
       f'<div class="box"><b>{money(low)} to {money(high)}</b>Range</div>',
       f'<div class="box"><b>{len(rows)}</b>Lines</div>',
       f'<div class="box"><b>{len(unpriced)} lines, {unpriced_value / total:.0%}</b>No public price ({money(unpriced_value)})</div>',
       "</div>", "",
       f"4 perception sensors out of the 20 allowed: two RTC500 scanners, the AT960 tracker and Spot's built-in cameras.", ""]
head = "| Item | Make and model | Qty | Unit price | Extended | Basis | Source | Notes |\n|---|---|--:|--:|--:|---|---|---|"
for g in GROUPS:
    mine = [r for r in rows if r["group"] == g]
    out += [f"## {g}", "", head]
    for r in mine:
        out.append(f"| {r['item']} | {r['model']} | {r['qty']} | {cell(r['unit'], r['lo'], r['hi'])} | "
                   f"{cell(r['ext'], r['ext_lo'], r['ext_hi'])} | {r['basis']} | {r['source']} | "
                   f"**Justification:** {r['why']}<br>**Price:** {r['price']} |")
    out.append(f"| **Subtotal** | | | | **{cell(sum(r['ext'] for r in mine), sum(r['ext_lo'] for r in mine), sum(r['ext_hi'] for r in mine))}** | | | |")
    out.append("")

out += ["## Grand total", "", "| Group | Estimate | Low | High |", "|---|--:|--:|--:|"]
for g in GROUPS:
    mine = [r for r in rows if r["group"] == g]
    out.append(f"| {g} | {money(sum(r['ext'] for r in mine))} | {money(sum(r['ext_lo'] for r in mine))} | {money(sum(r['ext_hi'] for r in mine))} |")
out += [f"| **Total** | **{money(total)}** | **{money(low)}** | **{money(high)}** |", "",
        "**Excluded from the total:** the hangar's existing bridge crane, which carries the overhead scanner with no lift, drone or extra structure; "
        "the hangar itself; and hosted computing, about $0.40 per aircraft at Modal's listed rates.", ""]

lh = LABOUR_HOURS * LABOUR_RATE
out += ["## Assumptions and exclusions", "",
        "**Scope.** Everything needed to scan an aircraft in a hangar that already has a bridge crane: robots, sensors, mounts, computer, network, safety items, calibration and installation. One system, bought new.", "",
        "**How ranges were set.**",
        "",
        f"- A price from one list or distributor: plus or minus {ONE_SELLER:.0%}.",
        "- Quote required: the lowest figure we found, up to the highest likely configuration (Spot), or a crane integrator's likely span (scan head).",
        "- Our estimates: a range for each line, wider where we found nothing to compare with.", "",
        "**Technical assumptions.**", "",
        "- Spot carries the RTC500 and its batteries (about 6.2 kg) within its 20.43 kg payload, on a bracket we have yet to source.",
        "- Software can start RTC500 scans and read the AT960. Both have vendor developer kits, which we haven't tested.",
        "- The crane's drives can take commands from software, and its scan head hangs within 0.5 mm (1 sigma) during a scan. No product publishes this figure.",
        "- The hangar matches its model to about a millimetre. If not, scan the empty hangar first and use that as the model. The tracker flags stations when it doesn't.", "",
        "**Left out.**", "",
        "- Software: ours is open source, so there's no licence. Vendor software beyond what ships with the hardware is not included.",
        f"- Setup labour: about {LABOUR_HOURS} hours at ${LABOUR_RATE}/hour, {money(lh)} ({LABOUR_RANGE[0]} to {LABOUR_RANGE[1]} hours, {money(LABOUR_RANGE[0] * LABOUR_RATE)} to {money(LABOUR_RANGE[1] * LABOUR_RATE)}). Covers commissioning, a first scan of the empty hangar and training.",
        "- Tax, shipping, service plans, spares and insurance.", ""]
body = "\n".join(out)
body += (DOCS / "bom-tail.md").read_text()
(DOCS / "bom.md").write_text(body)
print(f"total {money(total)}, range {money(low)} to {money(high)}, {len(rows)} lines, "
      f"{len(unpriced)} without a public price ({unpriced_value / total:.1%}, {money(unpriced_value)})")
