# Sensor configuration

The final system (fleet A) uses **4 perception sensors out of the 20 allowed**. Reflectors don't count, because they are passive targets.

| # | Sensor | Where | Job |
|---|---|---|---|
| 1 | Leica RTC500 laser scanner | On the back of a Boston Dynamics Spot | Sides, belly, wing undersides, engines, landing gear |
| 2 | Leica RTC500 laser scanner, upside down | On a stabilised head under the hangar crane | Crown, wing tops, tail |
| 3 | Leica AT960-LR laser tracker | Fixed on the perimeter walkway | Independent check of where the scanners stood |
| 4 | Spot's built-in stereo cameras | On Spot | Not used by our software. Counted to be on the safe side |

The values below are in [`config/sensors.yaml`](../config/sensors.yaml) and [`config/platforms.yaml`](../config/platforms.yaml), which the simulator reads directly.

## Leica RTC500

Sources: [Leica datasheet, June 2026](https://atgusa.com/wp-content/uploads/2026/07/Leica-RTC-specs.pdf) and [Leica technical specifications](https://rcdocs.leica-geosystems.com/docs/leica-rtc-series-laser-scanners).

| Property | Published | Used in the simulation |
|---|---|---|
| Field of view | 360° x 300° | The same: 360° x 150° on each side of the mirror. A 30° half-angle cone below the scanner is blind |
| Range | 0.5 to 130 m | The same. Object points are kept only within 13 m |
| Speed | Up to 2,000,000 points/s | Sets the shortest possible scan (below) |
| Range accuracy | 1.2 mm + 10 ppm (datasheet), 1.0 mm + 10 ppm (web page) | 1.2 mm, 1 sigma, as one constant offset per scan |
| Range noise | 0.2 mm at 10 m, 0.4 mm at 50 m | 0.15 mm + 0.005 mm per metre |
| Angular accuracy | 10 arcsec | 10 arcsec, random for every beam |
| Size and weight | 121 x 240 x 254 mm, 5.5 kg plus two 0.34 kg batteries | The same, for collisions and Spot's payload |
| Upside-down use | Supported | Crane scanner is inverted, so its blind cone points up |

Leica quotes these accuracies at 68% confidence on an 89% reflective target. We make them worse where a real scan would be worse:

- **Slanted hits.** Noise grows as the beam meets the surface at a slant, and nothing returns past 75°. This follows [Soudarissanane et al. 2009](https://gnss.curtin.edu.au/wp-content/uploads/sites/21/2016/04/Soudarissanane2009Incidence.pdf). It was not measured on glossy aircraft paint, for which we found no figure.
- **Missing points.** 1% of points are dropped at random (our assumption).
- **Platform motion.** The scanner moves slightly during a scan: 0.2 mm on Spot and 0.5 mm on the crane head, 1 sigma (our assumptions).

| Scan mode | Point spacing at 10 m | Time | Basis |
|---|---|---|---|
| Search | 25 mm | 30 s | Published setting, assumed time |
| Medium | 6 mm | 70 s | Published 1:40 minus 30 s of colour images |
| Fine | 3 mm | 210 s | Published setting, assumed time. At 2 million points/s it needs at least 92 s |

## Leica AT960-LR

Sources: [brochure](https://www.fullbright.com.tw/Catalog_file/HM/Leica/Leica_AT960_FB.pdf) and [user manual](https://www.metrica.gr/wp-content/uploads/Leica-AT-AT930-AT960-Man.-1.2.pdf).

| Property | Published | Used in the simulation |
|---|---|---|
| Horizontal field of view | 360° (brochure) | The same |
| Vertical field of view | -55° to +75° (user manual) | The same |
| Reflector range | 160 m diameter | 1.5 to 80 m (minimum assumed) |
| Resolution | Not published. The brochure gives a data rate of 1,000 points/s and distance accuracy of ±0.5 µm/m instead | Not modelled separately: the accuracy below covers it |
| Accuracy | ±15 µm + 6 µm/m (maximum permissible error) | A third of that as 1 sigma: 5 µm + 2 µm/m |
| Time per reading | 1,000 points/s | 5 s to find the reflector, 1 s to measure (assumed) |

Each scanner mount carries three [Leica 1.5" Red Ring Reflectors](https://shop.hexagonmi.com/na/en_US/USD/Catalog/Laser-Tracker/Reflectors/Red-Ring-Reflector-1-5%22/p/575784). Readings need a clear line of sight past the object, the hangar and the other robots. The reflector's ±30° acceptance angle is **not** simulated, so a real tracker would get fewer readings. This doesn't affect the point cloud, because the tracker is only a check.

## Boston Dynamics Spot

Source: [product page](https://bostondynamics.com/products/spot/).

| Property | Published | Used in the simulation |
|---|---|---|
| Top speed | 1.6 m/s | The same |
| Payload | 20.43 kg on T-slot rails (current product page; the 2020 specification sheet says 20.3 kg) | RTC500 with batteries is about 6.2 kg |
| Battery | 564 Wh, 90 min average, 180 min standby, 60 min recharge | The same, at 188 W standing and 376 W walking. Payload would shorten it |
| Size | 1,100 x 500 x 610 mm when walking | The same, plus scanner: 0.93 m tall in total |

Spot's odometry drift isn't published. We use 2.3% of the distance walked, from a [study of legged robots](https://arxiv.org/pdf/2507.11447), plus random drift in position and heading.

## Spot's built-in stereo cameras

Sources: [product page](https://bostondynamics.com/products/spot/) and [specification sheet](https://bostondynamics.com/wp-content/uploads/2020/10/spot-specifications.pdf).

Spot uses these cameras for its own obstacle avoidance. Our software doesn't read them, so they are not simulated. We count them as one sensor to be on the safe side.

| Property | Published |
|---|---|
| Field of view | 360° horizontal. Vertical not published |
| Range | 4 m |
| Resolution | Not published |
| Noise | Not published |
| Lighting | More than 2 lux |

## Crane

The hangar's own crane carries the scan head. Speeds of 0.6 (bridge), 0.5 (trolley) and 0.3 m/s (hoist) are within [typical crane ranges](https://www.sourcebyspec.com/encyclopedia/overhead-bridge-crane.html). Accelerations, travel limits and how still the head hangs are our assumptions and need checking on the real crane.

Anything marked `PLACEHOLDER` in the config files is an assumption of this kind.
