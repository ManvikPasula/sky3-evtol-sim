# 04: Fixed-wing VTOL configuration survey for Sky 3-1 (3-20 kg MTOW)

> **Status: historical research note** (written 2026-12-21 to 2026-12-22, before the simulator existed; not updated since, apart from the "Correction (current code)" notes). It surveys real fixed-wing VTOL aircraft and gives the first-order reasons behind the seven simulator presets. Its trade-study numbers are hand estimates, not simulator results. Current sources instead:
> - the presets as built: [src/vehicle/presets.js](../../src/vehicle/presets.js) and [SPEC.md](../SPEC.md) §3.2; their values and reasons: [PARAMETER_SET.md](../PARAMETER_SET.md) and [PHYSICS.md](../PHYSICS.md) §13;
> - simulated comparisons: [TRADE_STUDY.md](../TRADE_STUDY.md) with [trade-study/results.md](../trade-study/results.md) (all seven presets) and [DESIGN_COMPARISON_UPDATED_PHYSICS.md](../DESIGN_COMPARISON_UPDATED_PHYSICS.md) (tilt-2p2, quadplane, tailsitter-quad in closed loop);
> - where to put the four tilt-2p2 rotors: [MOTOR_PLACEMENT_STUDY.md](../MOTOR_PLACEMENT_STUDY.md) (ten placement variants, [SPEC.md](../SPEC.md) §3.4).

**Scope:** real aircraft, published specs, academic comparisons, and a first-order trade study for the seven simulator presets.
**Tags used on numbers:**
- **[S]** sourced: from manufacturer pages, datasheets, papers or news, cited inline.
- **[C]** my own calculation in this report. The script is reproduced in section 6.
- **[M]** expert knowledge or memory, unverified in this session.

**Network caveat:** WebFetch could not resolve hal.science, icas.org, mdpi.com or ntrs.nasa.gov. All [S] numbers therefore come from search-engine snippets of the cited documents, and the full texts were not read. Manufacturer figures are marketing numbers measured under ideal conditions. Where sources conflict, both values are given.

---

## 1. Real aircraft by configuration

### (a) "2+2" quad tilt-rotor: front pair tilts, rear pair fixed for lift (MAIN preset)

| Aircraft | MTOW / empty | Span / length | Payload | Endurance / range | Cruise | Notes |
|---|---|---|---|---|---|---|
| MakeFlyEasy **Freeman 2300** | 8 kg MTOW | 2300 mm / 1070 mm; wing 62 dm² | 0.9-1.0 kg recommended, 1.5 kg max (distributor) | 80 min; 60 km with 900 g (2019 manual), >80 km with 600 g | 18 m/s cruise; 10 m/s stall | The 2019 manual lists *2 front tilting motors + 2 tilt servos + 2 rear motors*, which is exactly the 2+2 layout. Payload bay 120×150×120 mm. Wind "Class 5". [S] [Freeman 2300 manual](http://fw.makeflyeasy.com/Freeman/), [UAVMODEL "Freeman 2+2 2300"](https://www.uavmodel.com/products/makeflyeasy-freeman-4-1-2300mm-uav-vtol), [3DXR](https://www.3dxr.co.uk/fixed-wing-c27/fixed-wing-kits-c105/make-fly-easy-mfe-freeman-2300m-wingspan-vtol-p4659) |
| MakeFlyEasy **Freeman 2100** (sold as "Freeman 2+2 2100") | 6.5 kg MTOW | 2100 mm / 1070 mm; wing 53 dm² | 600 g recommended | 80 min, 80 km with 600 g | 18 m/s; 10 m/s stall | Transport case 1.1 m (manufacturer) or 1.23 m (reseller). [S] [MFE Freeman 2100](https://en.makeflyeasy.com/index.php/freeman-2100/), [UAVMODEL](https://www.uavmodel.com/products/makeflyeasy-freeman-4-1-mini-2100mm-uav-vtol) |
| Archer **Midnight** (full scale) | n/a | n/a | n/a | n/a | n/a | 6 front tilting props + 6 rear fixed lift props, stopped in cruise. [S] [evtolcomparison](https://www.evtolcomparison.com/models/archer-midnight) |
| Wisk **Gen 6** (full scale) | n/a | n/a | n/a | n/a | n/a | 6 front tilting + 6 rear fixed. The aft props lock with their disc planes parallel to the longitudinal axis in cruise. [S] [evtol.news](https://evtol.news/news/wisk-6th-gen-breaks-cover) |
| Vertical **VX4** (full scale) | n/a | n/a | n/a | n/a | n/a | 4 front 5-blade tilting + 4 rear 4-blade scissor-folding props that stop and tuck in cruise. [S] [New Atlas](https://newatlas.com/aircraft/vertical-aerospace-first-flight-manned/) |

**How common it is.** Among small commercial UAVs the 2+2 is rare: the Freeman family is the clearest example. The market is dominated by 4+1 quadplanes and 2+1 tri-tilts. Among leading crewed eVTOLs (Archer, Wisk, Vertical), however, "tilt the front row, stop the rear row" is the dominant lift-plus-tilt layout.

**Autopilot support.** ArduPilot supports this layout directly. Set `Q_TILT_MASK=3` so only motors 1 and 2 tilt, and `Q_TILT_TYPE=2` for vectored yaw, where hover yaw comes from differential tilt of the front pair. [S] [ArduPilot tilt-rotor guide](https://ardupilot.org/plane/docs/guide-tilt-rotor.html)

### (b) Osprey-style wingtip twin tilt-rotor / bicopter

| Aircraft | Mass | Size | Performance | Notes |
|---|---|---|---|---|
| **Bell Eagle Eye** TR918 | ~1020 kg (2,250 lb) | Rotors ~3.05 m diameter ×2. Span 4.6 m (15.2 ft) or 7.37 m; sources conflict. | Turboshaft | Prototype crashed in 2006. [S] [Wikipedia](https://en.wikipedia.org/wiki/Bell_Eagle_Eye), [FAS](https://irp.fas.org/program/collect/eagle-eye.htm) |
| **KARI TR-60** | 210 kg MTOW (200 kg in a 2017 report) | 3 m span and 3 m length; ~5 m rotor tip-to-tip | 30 kg payload, 5-6 h, ~250 km/h, 55 hp rotary engine | [S] [UASweekly](https://uasweekly.com/2016/09/08/dx-korea-2016-kari-unveils-tr60-tiltrotor-uav/), [militaryfactory](https://www.militaryfactory.com/aircraft/detail.php?aircraft_id=1856) |
| **E-flite V-22 Osprey VTOL** (RC) | 418 g | 487 mm span and length | 3S 800 mAh, ~4 min | Motors: 2 × 2250 Kv nacelles **plus a 4000 Kv tail motor**. Even the toy needs an auxiliary pitch fan because it has no cyclic. [S] [AMain](https://www.amainhobbies.com/eflite-v22-osprey-vtol-bnf-basic-electric-airplane-487mm-efl9650/p965707) |
| Sensors 2021 bicopter tilt-rotor (research) | "Own mass 2 kg, payload 3 kg" (snippet ambiguous) | 2.35 m span | n/a | Two tilting pods on the wing. [S] [MDPI Sensors 21(18):5987](https://www.mdpi.com/1424-8220/21/18/5987) |
| **V-Coptr Falcon** (bicopter, no wing) | 760 g (730 g in some listings) | n/a | 50 min claimed, 4500 mAh | Shows the hover benefit of two large rotors. Pitch and yaw come from servo tilt. [S] [vcopter.com](https://falcon.vcopter.com/falcon-key-specs) |

**Notes.**
- The full-scale V-22 and Eagle Eye use **cyclic pitch** and a cross-shaft between the rotors. Small electric bicopters lack both, so pitch authority comes only from fore/aft rotor tilt about a CG located just below the rotor plane.
- ArduPilot's bicopter tilt (`Q_TILT_TYPE=3`, tailsitter frame class 10) is described in the source code as lightly tested. [S] [ArduPilot PR #10793](https://github.com/ArduPilot/ardupilot/pull/10793/files)

### (c) Quadplane / lift+cruise (4+1)

| Aircraft | MTOW / empty | Span / length | Payload | Endurance | Battery | Wind limits |
|---|---|---|---|---|---|---|
| **DeltaQuad Pro** | ~6.5 kg (review) | 2.35 m / 0.90 m; wing ~90 dm² | 1.2 kg | ~2 h, 100 km with 1.2 kg | 4S 23 Ah LiPo (~340 Wh [C]) | 9 m/s take-off/landing, 14 m/s cruise; cruise speed 16 m/s. [S] [DeltaQuad Pro manual v2](https://docs.deltaquad.com/deltaquad-pro-operations-manual-v2/vehicle-specifications), [dronerules](https://dronerules.world/drone/deltaquad-pro) |
| **DeltaQuad Evo** | 10 kg MTOW; empty 4.8 kg (6.8 kg with one battery) | ~2.69 m / 0.75 m | 3 kg (1 kg with dual battery) | 4-4.5 h | Semi-solid Li-ion, 6 cells, 22 Ah per pack (~490 Wh each [C]) | 12.5 m/s take-off/landing, 14 m/s cruise; cruise 16.5 m/s. [S] [DeltaQuad specs](https://www.deltaquad.com/resources/technical-specifications), [UST](https://www.unmannedsystemstechnology.com/company/deltaquad/evo-enterprise/) |
| **JOUAV CW-007** | 6.8 kg | 2.2 m / 1.3 m | 1 kg | 55 min, ~30 km range | n/a | Cruise 61 km/h. [S] [JOUAV](https://www.jouav.com/products/cw-007.html) |
| **Avy Aera** | 19.5 kg | 2.4 × 1.3 × 0.5 m | 3 kg (2 kg with parachute) | 60-100 min, 100-150 km | 1 kWh | [S] [Droniq](https://droniq.de/en/produkte/avy-aera/), [Avy](https://avy.eu/product/aera) |
| **Foxtech Great Shark 330** | ~20-24 kg; frame 6 kg | 3.2-3.3 m / 1.75 m | ~5 kg | ~2.5 h | n/a | Cruise 22-26 m/s. The manual states that *multicopter-mode power is about 5× fixed-wing power*. [S] [Foxtech manual](https://f.foxtech.com/manual/greatshark-manual-240113.pdf) |
| MFE **Fighter VTOL** | 11.5-13 kg | 2.43 m / 1.45 m; wing 72.5 dm² | 1.5 kg | >150 km with 600 g | n/a | 4+1 layout. [S] [ArduPilot setup guide](https://ardupilot.org/plane/docs/common-makeflyeasy-fighter-vtol.html) |
| Out of class (gas engine): **AV JUMP 20** | 97.5 kg | 5.7 m | n/a | 13+ h | Gas | [S] [AV](https://www.avinc.com/solution/jump-20/) |
| Out of class (gas engine): **ALTI Transition** | 12-18 kg | 2.76-3 m | 1-1.5 kg | 6-12 h gas; <10 min electric hover | Gas | [S] [sUAS News](https://www.suasnews.com/2016/06/44085/) |

### (d) Tri tilt-rotor

| Aircraft | MTOW | Span | Payload / endurance | Propulsion and notes |
|---|---|---|---|---|
| **Quantum Trinity F90+** | 5.0 kg | 2.394 m | 700 g; 90 min (export-restricted; 59 min default), 100 km / 700 ha | 2 front motors with **folding** props + 1 rear rigid prop. All tilt forward for cruise. **Only the rear motor thrusts in cruise**; the front motors are switched off. A rear-motor failure in cruise is covered by restarting the fronts. **Any propulsion failure in hover is generally fatal.** Battery Li-ion, but sources conflict (14.8 V hot-swap vs 6S4P 21.6 V 12 Ah). **Transport case 1002 × 830 × 270 mm**, 22.3 kg with 3 batteries. [S] [QS overview](https://quantum-systems.com/wp-content/uploads/2023/01/QS_TrinityF90_Overview_220912.pdf), [system description](https://sites.orbital.co.ke/drones/Trinity-F90-Brochure.pdf), [price list](https://progeasky.pl/wp-content/uploads/2020/01/191205_Pricelist_TrinityF90.pdf) |
| **Quantum Trinity Pro** | 5.75 kg | 2.394 m | 90+ min (59 min default) | 6S4P Li-ion, 21.6 V, 12 Ah, as 4 × 65 Wh packs = **260 Wh**. Wind **11 m/s in hover, 14 m/s in cruise** (tech sheet); Vertex lists 14 m/s continuous and 18 m/s gusts in cruise. [S] [QS tech sheet](https://lp.quantum-systems.com/hubfs/Downloadables/QS_INT_Trinity_Pro_Techsheet_241015_Screen.pdf), [battery listing](https://www.blueskiesdroneshop.com/products/quantum-systems-trinity-pro-spare-battery-pack) |
| **Foxtech Nimbus VTOL V2** | n/a | 1.8 m span, 1.3 m length | 0.8 kg | 6S 10-12 Ah LiPo. Cruise 15-16 m/s, stall 10-11 m/s. Tilt motors 2 × 3520; rear 4112 or X5008. The front motors tilt to fight wind in hover. [S] [Nimbus manual](https://www.foxtechfpv.com/product/fixedwing/2008202-Nimbus-manual-en.pdf) |
| **Heewing T1 Ranger VTOL** | 600-750 g (451 g empty) | 730 mm | 65+ min claimed (retailer) | 3 × 1806 2000 Kv motors, 2 tilt servos. [S] [Heewing](https://www.heewing.com/products/t-1-ranger-vtol-pnp) |
| **E-flite Convergence** | 771 g | 650 mm | 3S 2200-3000 mAh | 2 wing motors tilt + 1 fixed tail motor. [S] [AMain](https://www.amainhobbies.com/eflite-convergence-vtol-pnp-electric-airplane-multirotor-drone-650mm-efl11075/p541638) |
| NUDT tri tilt-rotor (Chen et al., 2017) | n/a | n/a | n/a | Yaw from differential tilt of the front rotors, a control-allocation design, Pixhawk autopilot. [S] [IJARS 2017](https://journals.sagepub.com/doi/10.1177/1729881416678141) |

**Note for preset 4.** The Trinity differs from the Freeman/Heewing tri layout: the *rear* rotor is the cruise thruster. The sim preset (2 front tilt + 1 rear lift with yaw tilt) matches Nimbus, Freeman-type and Convergence aircraft.

### (e) Tailsitter

| Aircraft | MTOW / empty | Span | Endurance | Battery | Wind | Notes |
|---|---|---|---|---|---|---|
| **WingtraOne Gen II** | 4.5 kg (4.8 dealer) / 3.7 kg | 1.25 m | 59 min max | 2 × 99 Wh | 12 m/s sustained, 18 m/s gusts in cruise; **8 m/s max ground wind** for take-off/landing | 2 motors; cruise 16 m/s. [S] [Wingtra spec](https://wingtra.com/wp-content/uploads/Wingtra-Technical-Specifications.pdf) |
| **WingtraRAY** | 5.4 kg (dealer, unverified) | 1.25 m | 59 min (45 min with LiDAR) | n/a | n/a | [S] [WingtraRAY spec](https://wingtra.com/wp-content/uploads/WingtraRAY-Technical-Specifications.pdf) |
| **ATMOS Marlyn Cobalt** | 6.4 kg max | 1.6 m | 50 min | 2 × 99.9 Wh, 670 g each | 12.5 m/s at ground, 15.3 m/s at cruise altitude | Needs a 2×2 m pad. [S] [Atmos specs](https://www.atmosuav.com/product/mapping-drone-marlyn), [brochure](https://www.blacklight.ro/web/b2b/images/uploaded/products/PDF/UAV_Marlyn_Cobalt.pdf) |
| **AV Quantix** | 2.27 kg | ~1 m | 45 min | n/a | n/a | 4 motors. [S] [army-technology](https://www.army-technology.com/projects/quantix-recon-unmanned-aircraft-system/) |
| **Bell APT 70** | n/a | n/a | 56 km with 70 lb (32 kg); 35 km with 100 lb | n/a | n/a | Speed >100 mph. Disassembles into pieces of ≤57 lb (26 kg). [S] [Bell fact sheet](https://www.fbcinc.com/source/virtualhall_images/MWC/Bell_APT_Fact_Sheet.pdf). The quad-biplane layout is [M]. |
| **TU Delft DelftaCopter** | 4.3 kg | n/a | Mission: 60 km in <1 h, in winds to 25 kt | n/a | n/a | Single 2-blade rotor with cyclic and collective, biplane delta wings, 20-25 m/s cruise. [S] [De Wagter 2018, JFR](https://onlinelibrary.wiley.com/doi/full/10.1002/rob.21789) |

### (f) Tilt-wing / tandem tilt-wing

| Aircraft | Mass | Span | Key data |
|---|---|---|---|
| **NASA GL-10** (50% scale) | 21 kg empty, 28 kg MTOW (62 lb), 7 kg payload | 3.05 m | 10 props (8 on the wing, 2 on the tail). **Measured max L/D = 7.2.** [S] [NASA/TM-2017-219794](https://ntrs.nasa.gov/api/citations/20180000765/downloads/20180000765.pdf), [evtol.news](https://evtol.news/nasa-greased-lightning/) |
| **NASA LA-8** (tandem tilt-wing) | 63 lb (28.6 kg) | 6 ft (1.83 m) | 8 props, 20 actuators, 2 × 8S 22 Ah LiPo (≈1.3 kWh [C]). [S] [NASA LA-8 slides](https://ntrs.nasa.gov/api/citations/20220006275/downloads/SimmonsEtAl_LA8_DOE_PTI_Modeling_Aviation22_Slides_v04292022_no_audio.pdf) |
| **Airbus Vahana Alpha One** | 815 kg MTOW (726 or 745 kg in other sources) | 6.25 m | 8 × 45 kW motors; batteries ≈ 1/3 of mass. [S] [Wikipedia](https://en.wikipedia.org/wiki/Airbus_A%C2%B3_Vahana) |
| **Dufour Aero2** | 150 kg, later 208 kg MTOM | ~6 m | 40 kg payload, 4 wing motors + 1 tail motor, hybrid, 400 km / 3 h, 150-170 km/h. [S] [Dufour](https://www.dufour.aero/post/dufour-aerospace-releases-final-aero2-design) |
| JAXA small quad tilt-wing; DLR AVIGLE | n/a | n/a | Small research tilt-wings with full transition flown or wind-tunnel tested. [S] [ICAS 2012/936](https://www.icas.org/icas_archive/ICAS2012/PAPERS/936.PDF), [AVIGLE](https://www.researchgate.net/publication/251401578_Design_and_wind_tunnel_tests_of_a_tiltwing_UAV) |

### (g) Quad tilt-rotor (all four tilt)

| Aircraft | MTOW / empty | Span / length | Payload | Propulsion / energy | Speeds and wind |
|---|---|---|---|---|---|
| **Wingcopter 178 Heavy Lift** | 18 kg (16 kg older) / 8.4 kg | 1.78 m / 1.32 m (AAIB) or 1.46 m (sheet) | 6 kg | 4 × Scorpion SII-4035 560 Kv; 2-4 × LiPo 22.2 V 16 Ah (≈355 Wh each [C]) | Cruise 24 m/s default, 42 m/s max. **Wind: 15 m/s take-off/landing, 20 m/s in flight.** In hover it yaws into the wind and tilts its rotors dynamically to reject gusts up to 20 m/s. Endurance 30-80 min with a 30% reserve. [S] [Wingcopter sheet](https://wingcopter.com/wp-content/uploads/2021/02/Technical-Details-Wingcopter-178-Heavy-Lift-A-Delivery-Variant-1-1.pdf), [AAIB 1/2021](https://assets.publishing.service.gov.uk/media/5fd8ced2e90e071be641bfb3/Wingcopter_178_Heavylift_registration_na_01-21.pdf), [UST 024](https://www.ust-media.com/ust-magazine/UST024/32/) |
| **Wingcopter 198** | 25 kg / 10 kg empty (20 kg with batteries) | 1.98 m / 1.52 m | 4.7-5 kg | 8 rotors, 4 of them tilt, for redundancy | 94 km range, 90 km/h. 15 min multicopter-only / 90 min fixed-wing. [S] [Wingcopter 198](https://wingcopter.com/wingcopter-198), [spec 2021](https://www.sisirl.com/wp-content/uploads/2018/01/Specsheet_Wingcopter-198.pdf) |

ArduPilot supports an all-tilt quad with `Q_TILT_MASK=15`. [S] (tilt-rotor guide, cited above)

---

## 2. Benchmark metrics derived from real aircraft [C]

**Specific cruise power ≈ E_batt / t_endurance / MTOW.** This includes hover and reserve, so it is an upper bound.

| Aircraft | Specific cruise power |
|---|---|
| Trinity Pro | 260 Wh / 1.5 h / 5.75 kg ≈ **30 W/kg** |
| DeltaQuad Pro | 340 Wh / 2 h / 6.5 kg ≈ **26 W/kg** |
| WingtraOne | 198 Wh / 0.98 h / 4.5 kg ≈ **45 W/kg** (short span, AR ~5) |
| Marlyn | 200 Wh / 0.83 h / 6.4 kg ≈ **38 W/kg** |

- **Sim acceptance band:** cruise electrical power of **25-45 W/kg** for 5-10 kg fixed-wing VTOLs at 15-18 m/s.
- **Hover-to-cruise power ratio:** Foxtech reports ≈5×. The first-order estimate in section 5 gives 6-8×. **Sim acceptance band: P_hover / P_cruise ≈ 5-9.**
- **Wind ratings, ground/hover vs cruise (m/s):**
  - Wingtra: 8 / 12-18
  - Marlyn: 12.5 / 15
  - Trinity Pro: 11 / 14
  - DeltaQuad Pro: 9 / 14
  - DeltaQuad Evo: 12.5 / 14
  - Wingcopter 178: 15 / 20

  Only the **all-tilt quad (Wingcopter)** is published above 12.5 m/s for take-off and landing.

---

## 3. Academic and industry comparisons

| Topic | Finding | Source |
|---|---|---|
| Optimised-configuration spread | 5 kg MTOW, 0.9 kg payload, 60 s hover. Each configuration was optimised for endurance; **cruise endurance differs by up to 34%** across tilt-rotor, "hover+cruise" (quadplane) and their 5TOL concept. Tailsitters were excluded. A follow-up concluded that the VTOL propulsion must be carefully optimised to avoid a mass penalty. | Stahl, Seren, Rößler, Hornung, ICAS 2018-0169; Stahl et al., DGLR 2019 [S] [ResearchGate](https://www.researchgate.net/publication/328789807) |
| eVTOL classes | Multirotor is most efficient in hover, vectored thrust is best in cruise and range, lift+cruise is a compromise. The best configuration depends on the mission. Kitty Hawk Cora needs >4× the energy per minute of hover of an EHang 184 at 2× the disk loading. | Bacchini & Cestino, *Aerospace* 6(3):26, 2019 [S] [doi](https://doi.org/10.3390/aerospace6030026) |
| Review | Tailsitters: the large exposed fuselage and wing area makes them more prone to wind, especially at take-off and landing, and hover efficiency suffers because more power goes into stabilisation. Tiltrotors: multicopter-like agility at low speed. The review includes tables comparing platforms and control methods. | Ducard & Allenspach, *Aerosp. Sci. Tech.* 118:107035, 2021 [S] [ScienceDirect](https://www.sciencedirect.com/science/article/pii/S1270963821005459) |
| Survey | Taxonomy of hybrid UAVs (tailsitter, convertiplane bi-/tri-rotor, etc.), with modelling and control. | Saeed, Younes, Cai & Cai, *Prog. Aerosp. Sci.* 98:91-105, 2018 [S] |
| Tilt-rotor / tilt-wing review | Preliminary design, constraint analysis and propulsion sizing for tilt-rotor and tilt-wing UAVs. | Misra et al., *J. Eng.* 2022:1803638 [S] |
| Quadplane hover wind limit | 13 kg Baby Shark quadplane: **max trimmable airspeed 25 m/s nose-into-wind but only 7 m/s at 90° sideslip**. Yaw is the weakest axis, because in-plane rotor torque is much smaller than out-of-plane torque. Lifting surfaces lower hover wind limits compared with a quadcopter. | Koning et al., AIAA SciTech 2025-1827 [S] [AIAA](https://arc.aiaa.org/doi/10.2514/6.2025-1827) |
| Stopped lift-prop drag | Retracting lift props cuts parasitic drag by **38%**, giving +21% cruise speed or +13% range. | *Aerosp. Sci. Tech.* 109:106429, 2021 [S] [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S1270963820311111) |
| Stopped-prop orientation | Up to **+30% drag** with blades perpendicular rather than parallel to the flow; L/D changes by up to **36%** with parked azimuth; lift is barely affected. | *Aerosp. Sci. Tech.* 2023, S1270963823004492 [S] |
| Tiltrotor download | Hover download ≈ **10-15% of thrust** (V-22 ≈ 10%), concentrated near the wingtip under the rotor axis. | Polimi DROAG; NASA TRAM [S] [Potsdam AHS](https://rotorcraft.arc.nasa.gov/Publications/files/Potsdam_AHSF02.pdf) |
| Tilt-wing | No download (wing in the slipstream). One snippet reports ≈15% lower mission energy than a tiltrotor, but this is offset by higher disk loading and heavy tilt actuators. | J. Aircraft "Rotor sizing effects on a tiltwing eVTOL"; Excalibur report [S, snippet only] |
| Tilt-wing gusts | Near-hover and near-cruise states recover from gusts ≤13 m/s, but **at 20-60° wing tilt, gusts of 3-6 m/s can destabilise** the aircraft. | EUCASS 2019-0137 [S] [EUCASS](https://www.eucass.eu/doi/EUCASS2019-0137.pdf) |
| Tailsitter | Tailsitter uses ≈ **½ the power** of an equivalent quadrotor but has **38% lower crosswind resistance**. | Wang et al., cited in a quadrotor-tailsitter design paper [S] [RG](https://www.researchgate.net/publication/317933334) |
| Transition energy | Optimal quadplane transition gives **−70% transition energy** compared with a zero-pitch reference; optimal hover-to-hover traversal saves 71% over pure vertical flight for a 500 m leg. Electric quadplanes are more sensitive to transition profile than hybrid ones. | ICAS 2022-0576; JGCD doi 10.2514/1.G008907 [S] |
| Motor-out | Over-actuated tilt-rotor quadplanes can hold hover after a single motor loss through re-allocation. Fault tolerance of hybrid VTOLs is still under-researched. Tilt-wing back-transition is the most failure-sensitive phase. | arXiv 2205.05533; AIAA 2025-0317 [S] |

---

## 4. Pros and cons by configuration (Sky 3-1 lens)

Notation: DL = disk loading. The Δ values in the first two rows are [C] from the model in section 5 (MTOW 10 kg, 1.5 kg payload); everything else is qualitative judgement [M] informed by section 3.

| Criterion | 2+2 tilt | Osprey twin | Quadplane 4+1 | Tri-tilt | Quad tailsitter | Tandem tilt-wing | Quad tilt |
|---|---|---|---|---|---|---|---|
| Hover DL (N/m²) at 10 kg, default props | 215 (4 × 15") | **168** (2 × 24") | 215 | 263 | 287 (4 × 13") | 246 | 215 |
| Hover electrical power (kW) | 1.92 | **1.71** | 1.83 | 2.12 | 2.12 | 1.93 | 1.95 |
| Download (% of T) | 2-5 | **8-12** | 2-5 | 2-5 | ~0-2 | ~0 | 2-5 |
| Cruise extra ΔCD0 | +0.006 (2 stopped props + booms) | +0.003 | **+0.009** (4 stopped props + booms) | +0.005 | +0.002 | +0.004 | +0.003 |
| Cruise prop efficiency η_p | 0.62-0.70 (shared prop) | 0.65-0.72 | **0.75-0.82** (dedicated pusher) | 0.62-0.70 | 0.58-0.66 | 0.65-0.70 | 0.60-0.68 (4 lightly loaded props) |
| Mass not used in cruise | 2 stopped rotors | ~0 | 4 rotors + booms ≈ 10-12% MTOW | 1 rotor | 0 | 0 (heavy pivots instead) | 0 (4 tilt mechanisms) |
| Transition | Smooth: front tilt, rear throttles down. No pusher needed. | Pitch-sensitive; large gyroscopic moments | Simplest: pusher accelerates at fixed attitude | Smooth | Fast pitch-over with altitude excursion | Wing stall risk in back-transition and gusts at 20-60° | Smooth |
| Hover gust (10 m/s) | Good: front tilt vectors ±horizontal force; needs weathervaning | **Poor**: weak pitch authority without cyclic | Fair: pusher assist plus weathervane; 7 m/s crosswind limit | Good (Trinity 11 m/s) | Poor to fair (Wingtra 8 m/s ground; Marlyn 12.5) | Poor in transition | **Best** (Wingcopter 15 m/s) |
| Single motor-out in hover | Partial, if per-rotor T/W allows (see section 5) | None | None (quad lift) unless octo | None (Trinity: fatal) | None | Limited | Partial (re-allocation) |
| Actuators beyond a fixed-wing | 4 motors + 2 tilt | 2 motors + 2 tilt (+ tail fan or cyclic) | 5 motors, 0 tilt | 3 motors + 2-3 tilt | 4 motors, 0 tilt (no gear) | 4 motors + 2 high-torque wing pivots | 4 motors + 4 tilt |
| CG tolerance / payload swap (SKY3-007/017) | **Wide**: CG between rotor rows | **Very narrow**: on rotor axis | **Wide** | Narrower: CG near front pair | Narrow: hover axis plus flying-wing static margin | Moderate | Wide |
| Payload bay 300×200 mm, level, clear of ground | Easy | Easy (rotor ground clearance issue) | Easy | Easy | **Hard**: body rotates 90°, sits on its tail | Easy | Easy |
| Trunk transport (SKY3-014) | Wing halves + 2 booms | Large rotors and tip nacelles; must fold | Wing halves + 2 booms | **Proven** (Trinity case 1002×830×270 mm) | Compact | Two split wings with pivots | Wing halves + booms/nacelles |

**What each configuration is best at.**
- **2+2:** best balance of hover gust authority, wide CG range and cruise cleanliness for a small team. It is ArduPilot-native, needs only 2 tilt servos, and is used at full scale by Archer, Wisk and Vertical.
- **Osprey:** lowest hover disk loading and cleanest cruise, but worst controllability and CG tolerance without cyclic. Best avoided at this scale.
- **Quadplane:** simplest and most robust to build, tune and repair. Best cruise propulsive efficiency, at the price of dead mass and drag. The PX4 "Standard VTOL" is the reference implementation.
- **Tri-tilt:** lowest part count among tilters, proven 2.4 m class endurance (Trinity, 90 min), compact transport. No motor-out tolerance.
- **Quad tailsitter:** fewest actuators and no dead weight, but wind-sensitive at landing and poor for a large level payload.
- **Tandem tilt-wing:** no download and a smooth slipstream over the wing, but heavy and complex. Low measured L/D (GL-10: 7.2) and a dangerous mid-transition gust window.
- **Quad tilt:** best hover wind tolerance and level-attitude station keeping (Wingcopter), with some motor-out potential. Costs 4 tilt mechanisms and lightly loaded props in cruise.

---

## 5. First-order trade study for Sky 3-1 [C]

> Correction (current code): this is a pre-simulator hand estimate. The simulator's results, which differ in ranking, are in `docs/trade-study/results.md`.

**Model.**
- Hover: `P_hov = (W(1+d))^1.5 / sqrt(2ρA) / (FM·η_m·η_esc)`.
- Cruise: `P_cr = ½ρV³S(CD0+ΔCD0+CL²/(πeAR)) / (η_p η_m η_esc)`.

**Common inputs.**

| Parameter | Value |
|---|---|
| MTOW | 10 kg |
| Payload | 1.5 kg |
| Avionics | 0.8 kg (Jetson/RPi + Pixhawk + GPS + telemetry + servos) |
| Clean CD0 | 0.032 |
| Default wing | S = 0.65 m², AR = 8.9 (≈2.4 m span), e = 0.80 |
| η_m / η_esc | 0.85 / 0.95 |
| Battery | 200 Wh/kg Li-ion pack, 85% usable, 15% reserve |
| Hover allowance | 2.0 min hover-equivalent (take-off, climb, both transitions, landing) |
| Cruise speed | 18 m/s (≈1.8× the 10 m/s gust) |

**Per-configuration assumptions.**

| Config | Airframe mass | Propulsion mass | d (download) | FM | ΔCD0 | η_p |
|---|---|---|---|---|---|---|
| 2+2 | 2.6 kg | 1.75 kg | 0.04 | 0.63 | 0.006 | 0.66 |
| Osprey | 2.7 kg | 1.94 kg | 0.10 | 0.68 | 0.003 | 0.70 |
| Quadplane | 2.6 kg | 1.84 kg | 0.04 | 0.66 | 0.009 | 0.78 |
| Tri-tilt | 2.6 kg | 1.54 kg | 0.04 | 0.63 | 0.005 | 0.66 |
| Tailsitter (AR 6.5, S 0.70) | 2.3 kg | 1.34 kg | 0.02 | 0.64 | 0.002 | 0.62 |
| Tilt-wing (AR 7, e 0.72) | 2.9 kg | 1.74 kg | 0 | 0.63 | 0.004 | 0.68 |
| Quad tilt | 2.6 kg | 1.91 kg | 0.04 | 0.62 | 0.003 | 0.64 |

**Results.**

| Config | P_cr at 18 m/s (W) | W/kg | L/D | E needed for 45 min (Wh) | Battery needed (kg) | Mass slack at 10 kg (kg) |
|---|---|---|---|---|---|---|
| 2+2 | 278 | 27.8 | 11.9 | 377 | 1.89 | +1.46 |
| Osprey | 250 | 25.0 | 12.5 | 338 | 1.69 | +1.37 |
| Quadplane | **246** | 24.6 | 11.4 | 340 | 1.70 | +1.56 |
| Tri-tilt | 274 | 27.4 | 12.1 | 382 | 1.91 | +1.65 |
| Tailsitter | 313 | 31.3 | 11.3 | 423 | 2.11 | +1.95 |
| Tilt-wing | 307 | 30.7 | 10.5 | 408 | 2.04 | +1.02 |
| Quad tilt | 273 | 27.3 | 12.5 | 374 | 1.87 | +1.32 |

**Takeaways.**
- **All seven close the 45-minute requirement at 10 kg on paper**, and the spread is ±13%. That is consistent with Stahl's ≤34% spread. The ranking is dominated by the assumed η_p and ΔCD0, so these are the parameters the simulator must model carefully:
  - BEM props at high advance ratio J.
  - Stopped-prop drag as a function of parked azimuth.
  - Boom drag.
- **Hover energy is significant.** 2 min × ~1.9 kW ≈ 64 Wh is **≈ 24% of mission energy**. Every 30 s of hover costs ≈ 4 min of cruise, so hover time and disk loading matter.
- **Tilt-prop pitch trap [M/C].** For tilt props the cruise thrust per prop is only ≈ 4 N against ≈ 22 N hovering. A low-pitch hover prop (P/D ≈ 0.33, e.g. 15×5) has a zero-thrust advance ratio J0 ≈ 0.35-0.4 [M], so at 18 m/s it must spin ≥ 9000 rpm and η_p falls to ≈ 0.5. **Recommendation:** front tilt props at P/D ≈ 0.5-0.6 (e.g. 15×8 or 16×8) and rear lift props at P/D ≈ 0.3-0.4. The rear props must be parked at a controlled azimuth, aligned with the flow.
- **Motor-out tolerance for 2+2 [C].** If a rear motor fails, the survivor must carry the rear share f_r of the weight. Survivable descent requires `(T/W_total)/4 ≥ 1.15·f_r`. With f_r = 0.5 this needs **T/W ≥ 2.3**; with T/W = 1.8 it needs f_r ≤ 0.39 (CG biased forward). The tilting front pair supplies the yaw. A front-motor failure is not recoverable without very high margin.
- **T/W ≥ 1.8 (SKY3-009).** At 10 kg this is 177 N of static thrust:
  - 44 N per rotor for 4-rotor layouts.
  - 59 N per rotor for tri-tilt if loads are equal; the front rotors typically carry 60-70%, so ≈ 62 N each.
  - 88 N per rotor for Osprey.
- **Hover in 10 m/s gusts (SKY3-008/009).**
  - Weathervaning into the wind is mandatory for any winged VTOL: Koning gives only 7 m/s trimmable at 90° sideslip.
  - The aircraft should hold position with a horizontal force from tilt or pusher instead of pitching the wing. A wing at α≈ −20° in a 10 m/s headwind adds downforce: q = 61 Pa, CL ≈ −0.8, S = 0.65 m² gives ≈ −32 N, or −33% of weight.
  - Tailsitter broadside area: q·S·CD ≈ 61 × 0.6 × 1.2 ≈ 44 N (≈45% W). It needs about 24° of lean and leaves little attitude margin.
- **Trunk transport (SKY3-014).** Items enter through the 995×515 opening and lie on the 1065×945 floor.
  - Panels up to ≈1.06 m fit straight; ≈1.3-1.4 m fit diagonally for thin wings, but this needs checking. A 2.2-2.4 m span with 2 wing halves of ≤1.15 m, or 3 pieces, plus a ≤1.0 m fuselage is feasible.
  - The Trinity's 2.39 m span packs into a **1002×830×270 mm** case, which fits both the floor and the opening when inserted edgewise. This is direct evidence that a 2.4 m class aircraft can meet SKY3-014.
- **Cold (−10 °C) [M].** Li-ion usable capacity falls to ≈80-85% and internal resistance roughly doubles, so the hover-current sag is worst at take-off. Size the battery with ≥20% margin over the [C] table.

**Plausibility against Sky 3-1.** Requirements: 45 min, 1.5 kg payload, sedan trunk, 10 m/s gust hover, T/W ≥ 1.8.

| Config | Verdict |
|---|---|
| **2+2 tilt** | Meets all, with weathervaning and props sized for T/W ≥ 1.8 (≥ 2.3 for rear-motor-out). |
| **Quad tilt** | Meets all; best gust margin; most actuators. |
| **Quadplane** | Meets all, but 10 m/s gusts are marginal crosswind. Needs pusher-assisted hover (PX4 `VT_FWD_THRUST_*`) and weathervane. |
| **Tri-tilt** | Meets endurance and transport (Trinity proves both). 1.5 kg payload pushes MTOW to ~9-10 kg, double Trinity's. Narrower CG range; no motor-out tolerance. |
| **Tailsitter** | Endurance OK. Gust hover and the 300×200 mm level payload are doubtful; Wingtra's ground limit is 8 m/s. |
| **Tandem tilt-wing** | Endurance marginal (heavy, low L/D); gust risk in transition; complex. |
| **Osprey twin** | Endurance OK, but gust hover and CG/payload interchangeability are not credible without cyclic or a tail fan. |

**Subjective weighted score [M].** Scores are 1-5. Weights: efficiency 0.30, gust 0.20, payload/CG 0.15, complexity 0.15, transport 0.10, motor-out 0.10.

| Config | Score |
|---|---|
| Quad tilt | **4.10** |
| 2+2 | **4.05** |
| Quadplane | **3.90** |
| Tri-tilt | 3.50 |
| Tailsitter | 2.95 |
| Tilt-wing | 2.70 |
| Osprey | 2.60 |

The top three are within noise. The sim should let the team compare them under their own weights.

---

## 6. Defaults suggested for the simulator presets (10 kg baseline) [C/M]

> Correction (current code): the presets were not built from this table (props, motors, spans and batteries differ). `src/vehicle/presets.js` is authoritative.

Common baseline for all presets:
- Wing span 2.4 m, S = 0.65 m², taper 0.6, NACA 4412-like airfoil, CD0 airframe 0.032.
- V_cruise 18 m/s, stall ≈ 11-12 m/s at CL_max 1.3.
- Transition airspeed ≈ 1.2 V_stall ≈ 14 m/s.

| Preset | Rotors (D × pitch, Kv class) | Tilt range | Battery |
|---|---|---|---|
| 1. 2+2 | Front 2 × 15×8, rear 2 × 15×5. Motors ~4114-class, 400 Kv. | Front −5° to 95° (beyond vertical for braking and gust); rear fixed, parked parallel to flow | 6S, 2 × 10 Ah Li-ion (≈ 430 Wh) |
| 2. Osprey | 2 × 24×10 at the wingtips, ~5010-class, 300 Kv | Both nacelles 0-100°; differential for yaw; collective fore/aft for pitch | 6S, 20 Ah |
| 3. Quadplane | 4 × 15×5 lift, 1 × 13×8 pusher | None | 6S, 20 Ah |
| 4. Tri-tilt | Front 2 × 16×8, rear 1 × 15×5 | Front 0-95°; rear yaw tilt ±25° | 6S, 20 Ah |
| 5. Quad tailsitter | 4 × 13×6.5; span 1.8 m; S 0.70 m² | None; whole body pitches 90° | 6S, 20 Ah |
| 6. Tandem tilt-wing | 4 × 14×7; two wings, each 2.0 m span | Wing tilt 0-90°; flaps recommended | 6S, 20 Ah |
| 7. Quad tilt | 4 × 15×7 | All four tilt −5° to 95° | 6S, 20 Ah |

Hover thrust check (all presets): at T/W 1.8, each rotor of a 4-rotor preset needs ≥ 44 N static thrust.

**Reproduction.** The section 5 results were produced by a temporary research script (`cfg_est.py`, not kept in this repository). The equations and inputs above fully specify the calculation, so the simulator's BEM and strip models should reproduce these values within about ±20%.
