<h1>AGX Formula Racing: Strategy and Iteration Report</h1>
<div class="subtitle">COMP7608A Large Language Model · AGX course competition, 15 November – 15 December 2026 · Racing track · Solo team (display name: PyZ)</div>

## 1. Overview and final submission

The task was to write a Python driver (`agent.py`) and a complete car design (`design.json`) for the AGX Formula race. Each match has ten cars: every car first runs one timed qualifying lap to set the grid, then all ten run a four-lap race. More completed laps rank ahead, and within the same lap count the earlier crossing wins. Every 1/30 s the platform sends the driver a legal observation:

- its own car state;
- a 24-row, 360 m track preview;
- the weather;
- nearby rivals.

The driver returns seven fields: `throttle`, `brake`, `steer`, `ers_mode`, `aero_mode`, `pit_request` and `pit_compound`. Matches rotate across three circuits: Parkland, Highland and Crossover.

I submitted six main versions. The final one is **V6**. It is a two-file ZIP whose `agent.py` uses only Python's standard `math` module, with the public circuit geometry embedded as constants. The car design was kept identical to the course example throughout (Section 2.6).

| Version | Platform version ID / bundle | Git commit | `agent.py` SHA-256 (prefix) | Raced (UTC) |
|---|---|---|---|---|
| V1 (course starter) | `eb60e4b4-59c6-4459-9320-6e2546182862` | `4c24b06` | `fec53b35…` | 13 – 16 Nov |
| V2 | `41ceca59-9616-4483-992b-2af98c777467` | `22b3d5f` | `74ba0411…` | 16 – 17 Nov |
| V3 | `c3db22dc-7e2e-4c14-beb6-4bf2da9a1426` | `edc22c2` | `133f9982…` | 17 Nov |
| V4 | `187966a5-1dc3-48ec-bfaf-afba5e275001` | `ad7f0e8` | `b888ee5e…` | 17 Nov |
| V5 | `7da3bf3fba9b` (bundle) | `46f1345` | `8fd6c6dd…` | 17 – 19 Nov |
| **V6 (final)** | `37eae42f1e81` (bundle) | `0254da1` (merged `73a4361`) | `d1640a8c…` | 19 Nov – 15 Dec |

For V5 and V6 the platform identifier shown is the bundle ID: the first 12 hex digits of the uploaded ZIP's SHA-256. These match my build manifests (V6 ZIP SHA-256 `37eae42f1e81bc8c…`).

Every version that raced is frozen in the repository under `baselines/v1 … v5/`, and V6 is in `agent/`. This made it possible to check which version produced each downloaded log, by replaying the frozen source on the recorded observations and comparing its actions with the recorded ones.

## 2. Strategy: the final V6 driver

<figure><img src="figures/fig1_pipeline.png"><figcaption>Figure 1. V6 decision pipeline, executed for every observation (30 Hz). The orange blocks feed every stage.</figcaption></figure>

### 2.1 Map matching and the speed profile
The driver identifies the circuit by its coordinate period (`track_length_m`). It then checks that the first three live preview curvatures agree with the embedded public map to within 1.2×10⁻⁴ m⁻¹. If they disagree, it falls back to a conservative 45 m/s planner that uses only the live preview.

For a known map, each circuit has a precomputed speed limit about every 2 m, for eight lateral-offset lanes (0 to 7 m). Each limit comes from two sources:

- the corner limit √(a_lat / |k|), where k is the curvature;
- a backward braking pass that enforces v² ≤ v_next² + 2·a_brake·ds. The pass is applied twice so that braking constraints carry across the start/finish line.

At run time the target speed is the smaller of the current-corner limit and the profile value 0.2 s ahead, capped at a top speed of 90 m/s. All budgets are multiplied by one grip factor:

> grip = (1 − 0.55·wetness) × max(0.65, 1 − 0.4·tyre_wear) × grip_trust

### 2.2 Steering
Steering is a kinematic feed-forward plus two feedback terms. The feed-forward is atan(3.4·k), using the curvature 0.1 s ahead (at most 4 m) and corrected for the lateral offset. The feedback terms correct heading error and cross-track error. The command is normalised by the 0.30 rad steering limit and rate-limited to 4.5 per second.

The 3.4 m wheelbase was checked against the public replays. Across 575,000 frames from all cars, steering angle divided by (3.4 × path curvature) was 1.01–1.04 at every lateral load from 0.2 g to 2.6 g. So the car shows almost no understeer, and the simple feed-forward stays valid at racing speeds.

### 2.3 Longitudinal control
The pedals use a force model built from the telemetry the platform provides: drive force per ERS mode, effective mass, drag, rolling resistance, maximum brake force and the road grade.

The requested acceleration is 1.6·(target − speed) + the profile slope. It is limited by a friction-circle budget: 12·grip·√(1 − u²), where u is the lateral-load utilisation. The request is then converted into the throttle or brake fraction that produces exactly that force.

V6 adds one rule: on a stable, nearly straight road more than 2 m/s below target, the driver applies full throttle. "Stable" means:

- the map is trusted;
- heading error is below 0.10 rad and the car is within 0.75 m of its line;
- no wheel is sliding;
- in the wet, the car is above 20 m/s.

### 2.4 Traffic
The traffic layer handles four situations:

- **Start.** The car holds its staggered grid lane for 80 m, blends to the centre over the next 300 m, and starts no voluntary overtakes in the first 380 m.
- **Following.** The safe gap depends on speed, wetness and closing speed.
- **Overtaking.** The target lane is 3.2 m beside the car ahead. A pass starts only if the next 150 m is straight and a "sweep" check finds the whole lane change clear of every visible car. The chosen side is kept through bends.
- **Being lapped.** A faster car is identified from lap counts plus wrapped track position, not lap counts alone. The driver moves aside early, and only when the road is straight and wide enough, so it never cuts across a car that is already alongside.

### 2.5 Safety guards and pit strategy
The guards reduce the target speed in these cases:

- lateral offset above 1.5 m;
- heading error above 0.30 rad (target ≤ 10 m/s) or above 0.60 rad (target ≤ 5 m/s);
- the car near the road edge;
- fuel below 5 kg.

After any slide or large error, the driver waits 0.75 s before allowing extra power again.

A new **online grip trust** scale lowers all budgets by 0.15 per second while the car slides in a corner or under braking (floor 0.70) and recovers by 0.01 per second. If a race has less grip than planned, the car slows itself instead of leaving the road.

Pit strategy:

- In a dry race the two-compound rule is met by a stop from lap 1, requested inside a 200 m window before the pit entry.
- A wet race observed during the race waives the mandatory stop.
- In the pit lane the driver returns zero pedals; the platform moves the car through the lane.

### 2.6 Car design
I deliberately kept the course example design (wings 20/22, 60 kg fuel, 40 kg ballast, soft start tyres) in every version. This kept each version's comparison a test of the driver alone.

The public replays later showed the design was a secondary factor:

- in the 21 races I sampled, 50 of the 57 top-three cars used the example front wing, and 48 used the example rear wing;
- 10 of them also carried the full 60 kg of fuel.

Fuel load is still my main untested lever (Section 4.3).

## 3. Iteration and AI use

### 3.1 Development loop
Each iteration followed the same loop:

1. download my match logs, and from V5 on also the public replays;
2. check the export for integrity (row count, byte count and SHA-256 against the `export_complete` trailer);
3. confirm which version raced, by replaying the frozen source on the recorded observations; a tolerance of 1.5×10⁻⁵ gave an exact match on 20,192 of 20,192 actions for race 19 and 30,655 of 30,655 for race 20;
4. locate the failure in the telemetry;
5. change one thing;
6. test it;
7. upload it, activate it and watch the next matches.

The table below summarises the six versions. The sections after it give the details for the most important steps.

| Version | Problem found (evidence) | Change | Outcome on the platform |
|---|---|---|---|
| V1 starter | 4 of 11 races ended in first-lap damage; 1 disqualified for missing the dry two-compound rule; never more than 3 laps | — | Mean position 6.16 (32 races) |
| V2 | Grid cars all merged to the centre at the start; pit stop requested too late; 162 km/h cap | Hold grid lane for 80 m then blend; pit window from lap 1; wet waiver; cap raised to 198 km/h; better following | No first-lap damage in 6 races, but 2 races finished only 2 laps |
| V3 | Traffic geometry contradicted itself: candidate lanes ±2.5 m, but passing needed > 2.6 m and following used 2.8 m. A car stuck behind a centred car was speed-limited for 84% and 62% of two races | One 2.8 m clearance rule; target 3.2 m beside the car ahead; keep the committed side; predict the full lane-change time | Traffic limiting fell to 6.5 s per race, but a Highland hairpin crash ended race 19 |
| V4 | Race 19: curvature extrapolated 15–30 m ahead made the car turn in early, brake mid-corner and run wide (8.6 m off line, then damage) | Embedded public map; steering lead of 0.1 s; full-lap braking profile; force-based pedals | Off-line 95th percentile 3.0 → 0.8 m, sliding 23% → 3.7%, no damage; but only 2 laps, too slow |
| V5 | V4 limited net acceleration to 5·grip (about 2.75 m/s² in the wet) | Release up to 10·grip when stable; early yield to lapping cars | Still 3 laps; best lap 34–63% behind the winner |
| V6 | Public replays: V5 used only 40–50% of the car's grip, braking and speed | Budgets raised to about 70% of the measured envelope; full throttle; wet more conservative; online grip trust | Best-lap gap fell to 25% (median, from 46% under V5); mean position 5.63 over 249 races; 4 laps in 12 of 24 sampled races |

### 3.2 V1 → V3: finishing reliably
The first analysis covered 11 starter races and 199,187 decisions. It found that reliability, not speed, was the first problem:

- 4 races ended with first-lap damage, because both grid columns steered straight for the centre line at the start;
- 1 race was disqualified for the dry two-compound rule;
- no race reached 4 laps.

V2 fixed the start, the pit timing and the wet-race tyre plan. It removed first-lap damage, but a new traffic bug appeared, which V3 fixed.

**Testing lesson.** The V2 tests checked only that every action was *legal*. They never checked that the car could actually complete a pass. For V3 I therefore added closed-loop passing scenarios, including cases where the pass must fail safely.

### 3.3 V3 → V4: a single-car crash, diagnosed frame by frame
Race 19 (Highland) ended with damage at the 230 m hairpin, with no rival nearby. The frame-by-frame trace showed what went wrong:

- the curvature extrapolated from 15 m and 30 m ahead was wrong at the hairpin entry;
- the steering used a fixed 15 m look-ahead, so the car cut in early and braked mid-corner;
- the speed limit was released before the turn was complete;
- on the third pass the car ran 8.6 m wide.

V4 replaced the extrapolation with the exact public map. The same hairpin then peaked at 0.84 m off line in heavier rain. Sliding time fell from 23.3% to 3.7%, and the car had no damage.

### 3.4 V4 → V6: from "safe" to "fast enough"
V4 and V5 survived, but finished only 2–3 laps. To find out how much faster the car could go, I mined the **public replays**: full 24 Hz telemetry for all ten cars, downloadable without logging in. The replays were used only offline, to calibrate what the car can physically do, never as input to `act()`, as the platform rules require.

Across 21 races and about 3.8 million car frames, the field reached:

| Wetness | Cornering | Braking | Top speed |
|---|---|---|---|
| dry | about 2.5 g | 2.6–3.0 g | about 92 m/s |
| fully wet | about 1.4 g | — | — |

V5 used about 1.1 g of cornering, 0.6 g of braking and 216 km/h (its own cap), and it almost never used full throttle. The time loss was spread evenly: one Parkland lap lost 9.6 s in corners, 10.3 s under braking and 12.3 s on straights.

V6 therefore raised the budgets together:

| Budget | V5 | V6 |
|---|---|---|
| Cornering | 10–12 m/s² | 17 m/s² (13 m/s² in hairpins) |
| Braking | 5.5 m/s² | 14 m/s² |
| Top speed | 60 m/s | 90 m/s |
| Acceleration | 5·grip | 12·grip, plus full throttle |

Clean top-three cars sustain 17.2 m/s² at their 90th percentile in the dry, so V6's dry plan stays inside what they demonstrably do.

Two checks guarded the change:

1. **Corner-by-corner check against clean laps.** I compared V6's planned minimum speed in all 76 corner/condition pairs with the fastest lap by any incident-free car. With the V5 wet factor (0.45), V6 would have exceeded every clean lap in about half the corners on Highland and Crossover in heavy rain. I therefore raised the wet grip loss to 0.55. After that, only 4 pairs were above the fastest clean lap, each by less than 1 km/h.
2. **A replay-calibrated simulator.** I built a bicycle model whose limits come from the replays. It reproduced V5's real best laps to within 5–8%. In the model V6 was 15–25% faster on every circuit and wetness (Figure 2), and stayed at least 4.6 m inside the road edge in all 36 scenarios. I also lowered the model's grip below V6's own plan; V6 stayed on the road in 11 of 12 of those runs, thanks to the online grip trust.

<figure><img src="figures/fig5_model_laps.png"><figcaption>Figure 2. Calibrated-model lap times, V5 vs V6 (nominal case). The model is not the platform engine; it was used only to compare versions before uploading.</figcaption></figure>

### 3.5 My role, and how I directed several AI assistants
The direction, priorities and judgement in this project were mine. AI assistants were tools I directed: they made each iteration faster, but they did not decide what to change, what to ship, or when a result was good enough.

**What I decided and did:**

- **Set the order of goals.** I decided to finish reliably first and chase pace second. That order shaped V2 to V5.
- **Spotted when the strategy had to change.** After V5, I noticed my ranking falling even though the car no longer crashed. I concluded that the car had become too cautious, and asked for a comparison against the whole field rather than against my previous version. That analysis became the basis of V6.
- **Kept each change small and readable.** For V3, an assistant offered both a traffic fix and a corner-throttle change. I raced only the traffic fix and kept the corner change as a separate, unraced experiment, so its effect on results could be read cleanly. For the same reason, I kept the car design fixed in every version.
- **Approved and released every version myself.** I reviewed each proposed change against its evidence and test results, then uploaded it, activated it and checked from the next matches that it was really racing. V6 went into the main branch only after I reviewed and merged its pull request.

**How I organised the AI assistants.** I used more than one assistant, each with a defined job, and I was the person connecting them:

- **Different assistants for different jobs.**
  - V1 to V5: a desktop AI assistant in my local development environment did the log analysis and code.
  - From V5 onwards: a cloud-based coding assistant analysed the public replays and built V6 and its tests.
  - My private training logs stay on my own computer, which the cloud assistant could not reach. I assigned their checking to a separate local assistant and relayed the results between the two.
- **Written handovers.** When I moved the work to a new assistant, I had the previous one write a structured handover document: versions and hashes, rules learned, analysis pitfalls and open questions. I reviewed it before passing it on, so the project's knowledge stayed with me and the repository, not with any single tool.
- **The repository as shared memory.** Frozen versions, written rationales for each version, and tests meant that any assistant could continue from where the last one stopped. It also meant I could check new work against old evidence.
- **Claims are hypotheses until data supports them.** For example, the handover stated that V5's effect on the platform had not been verified. I had the next assistant check that against replays before proposing any new change. That check is what revealed the 40–50% capability gap.

**What the assistants did.** They did the bulk work: log parsers, statistical analyses over hundreds of thousands of observations, replay downloads, code drafts and refactoring, 148 regression tests, and first drafts of the change rationales.

**What I learned about working with AI:**

1. **Ask for behavioural tests, not just interface tests.** Tests that only checked the interface let the V2 traffic contradiction through. Only closed-loop scenarios caught it.
2. **Caution compounds.** Each version added sensible-looking safety margins: a 0.45 wet factor, 10 m/s² cornering, 5.5 m/s² braking, 5·grip acceleration. Together they produced a car at 40–50% of its capability. I found this only by comparing against the whole field, not against my own previous version.
3. **Local models need an external anchor.** Calibrating the simulator from replays, and checking it against my own real lap times, made its V5-vs-V6 comparison trustworthy. It still did not replace platform results.
4. **Context must be written down.** Switching assistants only worked because the evidence, decisions and open questions were recorded in documents and in the repository. Nothing important lived only in a conversation.

## 4. Results and reflection

### 4.1 Ranking trend
Figure 3 shows my finishing position in every match from the platform's public match history. Results are noisy, because the opponent mix changes and other cars' damage often decides positions 2–6. The moving average still shows the trend:

- **V1** (course starter) averaged **6.16** over 32 races.
- **V2** improved to **5.82** over 11 races.
- **V3–V5** (23 races in 17–19 Nov) slipped back to **6.13**. V3 lost one race to a crash, and V4 and V5 were reliable but too slow to complete four laps.
- **V6** averaged **5.63** over 249 races (19 Nov – 15 Dec), the best of any version. It held steady from the first half of the period (5.67) to the second (5.60).

The platform rating rose over the same period, from 1596.6 after the first starter races to about 1690 by the end of the competition. The improvement was real but modest: about half a place per race against V3–V5.

<figure><img src="figures/fig2_rank_trend.png"><figcaption>Figure 3. Finishing position per match (dots), 12-race moving average (line) and mean per version (bars; a lower position is better). V3–V5 are grouped because each ran only for hours.</figcaption></figure>

| Period | Matches | Mean position | Median | Top-3 share | Positions 8–10 |
|---|---|---|---|---|---|
| V1 (13–16 Nov) | 32 | 6.16 | 5.5 | 28% | 34% |
| V2 (16–17 Nov) | 11 | 5.82 | 7.0 | 27% | 27% |
| V3–V5 (17–19 Nov) | 23 | 6.13 | 7.0 | 17% | 26% |
| **V6 (19 Nov – 15 Dec)** | **249** | **5.63** | **6.0** | **21%** | **23%** |

### 4.2 Pace and capability
The telemetry tells a clearer story than finishing positions. Figures 4 and 5 compare V5 (21 races) with an evenly spaced sample of 24 V6 races before the deadline.

<figure><img src="figures/fig3_lap_gap.png"><figcaption>Figure 4. How much slower my best race lap was than the race winner's, per match and circuit.</figcaption></figure>

<figure><img src="figures/fig4_capability.png"><figcaption>Figure 5. Median capability use per race: my car under V5 and V6, and the race winners.</figcaption></figure>

V6 closed most of the pace gap:

- **Lap time.** The median best race lap went from **45.8%** slower than the winner under V5 to **24.8%** under V6. By circuit: Parkland 63% → 27%, Highland 47% → 22%, Crossover 34% → 27%.
- **Capability use.** Top speed rose from 217 to 294 km/h, braking from 0.53 to 1.03 g, and the 99th-percentile cornering load from 0.87 to 1.00 g. The full-throttle share rose from 0% to 8%.
- **Laps.** V6 completed all four laps in **12 of 24** sampled races, against 1 of 21 for V5.
- **Qualifying.** Every V6 qualifying lap was valid (24/24), including all 10 on Highland, where V5 timed out in 4 of 7 attempts.
- **Reliability.** Neither version retired with damage. V6 had more contact events (1.88 per race against 1.14), because a faster car meets more traffic.

The gain was uneven across conditions:

- **Dry** (wetness < 0.3): V6 finished four laps in 7 of 8 races, and its median gap to the winner was 19.9% (V5: 33.4%).
- **Heavy rain** (wetness ≥ 0.75): only 3 of 13 races reached four laps, and the median gap was 33.4% (V5: 62.1%).
- **Highland in heavy rain** was the weak spot: 6 races, a 29.7% gap, and only 2–3 laps each. That is the price of the extra wet caution chosen in Section 3.4.

This also explains why finishing positions improved less than lap times. Within a lap count, the order is set by crossing time. Being one lap short in rain, or still 20% slower in the dry, still loses to the cars that complete four quick laps.

### 4.3 What worked, what did not, and limitations
**What worked:**

- treating reliability first, which removed first-lap crashes (V2) and single-car damage (V4);
- strict attribution of every log to a frozen version;
- using the whole field's telemetry as the benchmark for V6.

**What did not:**

- in heavy rain the car was still too slow to finish four laps in most races; the extra wet caution in V6 traded pace for safety, and Highland in the rain remained the weakest case;
- the gains in finishing position were modest, because the ranking depends heavily on laps completed, on crossing time within a lap count, and on rivals' retirements;
- V6 had more contact events than V5 (1.88 against 1.14 per race), because the traffic logic was not updated for a faster car;
- three planned improvements were never implemented: ERS/aero strategy (winners harvest under braking, deploy on straights and use low-drag mode for 14–49% of a lap), a lighter fuel load (winners carry 7–20 kg, I carried 60 kg) and an optimised racing line (winners cut 1–4 m towards the apex).

**Limitations of the evidence:**

- finishing positions are noisy and the field kept improving, so a version's mean position mixes my changes with my opponents' changes;
- V3 and V4 each raced only briefly, so they are grouped with V5;
- the calibrated model and the replay statistics are approximations of an engine I could not run;
- the replay "envelope" includes cars that later crashed, which is why V6 targeted only about 70% of it.

### 4.4 What I would do next
I would continue to change one thing per version:

1. **ERS/aero strategy:** harvest (mode 0) under braking, deploy (mode 2/3) on straights, and use low drag on straights.
2. **Fuel load:** about 14 kg, together with a fuel-aware replacement for the 5 kg low-fuel guard.
3. **Racing line:** an offline-optimised lateral offset per circuit.
4. **Overtaking:** less restrictive pass conditions.

The aim of all four is to complete the fourth lap inside the time limit. I would judge each step on matched circuit and wetness, using the replay comparison tool built for V6.

## 5. Teamwork

I was a one-person course team, so I held every role:

- strategy owner and analyst (reading logs and replays, choosing each iteration's single focus);
- developer and tester (driver code, tools, tests);
- release manager (packaging, uploading, activating each version and monitoring its matches).

In practice I ran a small human–AI team. I was the lead: I set the priorities, gave the AI assistants their tasks, combined their outputs, and was accountable for every version that raced (Section 3.5). Working this way made a disciplined process essential:

- **Version control.** Every raced version is a git commit with a frozen copy under `baselines/`. Tests for older versions read the frozen copies, so a new version can never be silently compared with itself. V6 was merged through a reviewed pull request.
- **Decision log.** Each version has a written rationale (`docs/V2…V6`) recording the evidence, the change, what was deliberately kept, the tests and the known limitations. This let me, and any assistant I brought in, resume after a break without losing context.
- **Release routine.** Build the two-file ZIP with a manifest (size and SHA-256), smoke-test it in an isolated directory, upload it, wait for admission, click *Use this version in competition*, then confirm from the next replays that the new code is really racing. (V6 was confirmed by top speeds above V5's hard 216 km/h cap.)
- **Time management.** Matches run every two hours, so I batched analysis around downloads of 6–20 matches. I accepted that one person cannot iterate as quickly as larger teams, and put more weight on getting each change right.

## Appendix A. V5 → V6 parameter changes

| Item | V5 | V6 |
|---|---|---|
| Cornering budget | 10 / 11 / 12 m/s² (by curvature) | 13 (radius < 20 m) / 17 m/s² |
| Braking budget | 5.5 m/s² | 14 m/s² |
| Brake execution limit | −8·grip | −18·grip |
| Top speed | 60 m/s (216 km/h) | 90 m/s (324 km/h) |
| Acceleration budget | 5·grip (10·grip when stable) | 12·grip; full throttle on stable straights |
| Wet grip loss | 0.45 | 0.55 |
| Online grip trust | — | 0.70–1.00, lowered by corner or braking slides |
| Steering, traffic, pit, design | — | unchanged (checked by AST comparison) |

## Appendix B. Verification and reproducibility

- **Tests:** 148 unit and regression tests pass. 128 cover the frozen V1–V5; 20 are new V6 tests covering the action contract, the unchanged-function checks, budgets, full-throttle conditions, grip trust, the replay corner check and the calibrated full laps.
- **Package:** `agent.py` and `design.json` only; 65,251 bytes; ZIP SHA-256 `37eae42f…a83a`. About 35 µs per decision, about 1.2 s of CPU per match.
- **Analysis tools (in the repository):**
  - `tools/replay_analysis.py`: public replay download and comparison;
  - `tools/feedback_v6.py`: the calibrated model;
  - `report/collect_data.py`: the data for this report;
  - `report/make_figures.py`: the figures.
- **Data:** my own `training.jsonl` logs, which are not committed, and AGX public match history and replays.
