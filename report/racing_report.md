<h1>AGX Formula Racing: Strategy and Iteration Report</h1>
<div class="subtitle">COMP7608A Large Language Model — Racing game, solo team (PyZ)</div>

## 1. Strategy

My final driver, V6, is a rule-based controller that runs once per observation (30 Hz). It has five stages: identify the circuit and look up a precomputed speed profile, adjust the target for traffic, steer, set the pedals, and handle pit stops (Figure 1). Three cross-cutting pieces feed every stage: a grip estimate, a set of safety guards, and the tyre rules.

<figure><img src="figures/fig1_pipeline.png"><figcaption>Figure 1: Structure of the V6 driver.</figcaption></figure>

### 1.1 Speed profile

The driver identifies the circuit from `track_length_m` and checks the first three preview curvatures against the public map I embedded in the code. If they disagree by more than 1.2×10⁻⁴ m⁻¹, it switches to a conservative planner that uses only the live preview.

For each circuit I precompute a speed limit about every 2 m, for eight lateral offsets from 0 to 7 m. The limit is the corner speed √(a_lat/|k|), where k is the curvature, combined with a backward braking pass v² ≤ v_next² + 2·a_brake·ds. The braking pass runs twice so that the constraint wraps across the start/finish line. At run time the target is the smaller of the limit at the car's position and the limit 0.2 s ahead, capped at 90 m/s.

All budgets are scaled by one grip factor:

<p class="eq">grip = (1 − 0.55·wetness) · max(0.65, 1 − 0.4·tyre_wear) · grip_trust</p>

### 1.2 Steering

Steering is a kinematic feed-forward, atan(3.4·k), plus feedback on heading and cross-track error. The curvature is read 0.1 s ahead (at most 4 m) and corrected for the car's lateral offset. I checked the 3.4 m wheelbase against the public replays: over 575,000 frames from all cars, the steering angle divided by 3.4 × path curvature stayed between 1.01 and 1.04 from 0.2 g to 2.6 g of lateral load. The car has almost no understeer, so the same feed-forward works at racing speed.

### 1.3 Throttle and brake

The pedals use the force data the platform reports: drive force for each ERS mode, effective mass, drag, rolling resistance, maximum brake force, and the road grade. The requested acceleration is 1.6·(target − speed) plus the slope of the speed profile. It is capped by a friction-circle budget 12·grip·√(1 − u²), where u is how much of the lateral grip is already in use. The request is then converted into the exact throttle or brake fraction that produces that force. When the car is stable on a nearly straight road and more than 2 m/s below target, it simply uses full throttle.

### 1.4 Traffic

At the start the car holds its grid lane for 80 m, then blends to the centre over the next 300 m, and makes no voluntary overtakes in the first 380 m. When following, the gap grows with speed, wetness and closing speed. To overtake, the car aims for a lane 3.2 m beside the car ahead. It starts the move only when the next 150 m is straight and a sweep check shows the whole lane change clear of every visible car, and it keeps the chosen side through the following bend. A faster car about to lap me is identified from lap count plus wrapped track position. The driver moves aside early, on a straight, and never cuts across a car that is already alongside.

### 1.5 Safety guards and pit stops

The target speed drops when the car is more than 1.5 m off its line, near the road edge, or low on fuel. It also drops when the heading error is large: above 0.30 rad the target is at most 10 m/s, and above 0.60 rad at most 5 m/s. After a slide the driver waits 0.75 s before allowing extra power again.

V6 also keeps an online grip-trust factor. It falls by 0.15 per second while the car slides in a corner or under braking, down to a floor of 0.70, and recovers by 0.01 per second. If a race has less grip than expected, the car slows itself down instead of running wide.

For pit stops, in a dry race the driver meets the two-compound rule by requesting a stop from lap 1, inside a 200 m window before the pit entry. Once rain is seen during the race, the mandatory stop is dropped.

### 1.6 Car design

I kept the course example design in every version: wings 20/22, 60 kg of fuel, 40 kg of ballast, soft starting tyres. This way each version tested the driver only. The replays later supported this choice: in 21 sampled races, 50 of the 57 top-three cars used the same front wing as the example, and 10 of them also carried the full 60 kg of fuel. Fuel load is the main design lever I did not try (Section 3.3).

## 2. Iteration and AI use

### 2.1 How I iterated

Every version went through the same loop. I downloaded my match logs, and from V5 onwards also the public replays. I checked each log export against its trailer (row count, byte count and SHA-256). I confirmed which version had raced by replaying its frozen source on the recorded observations: for races 19 and 20 the replayed actions matched all 20,192 and 30,655 recorded actions. Then I found the failure in the telemetry, changed one thing, tested it, uploaded and activated the new version, and watched the next matches. Table 1 summarises the six versions.

<p class="tcap">Table 1: Versions, the evidence behind each change, and the result.</p>

| Version | Problem (evidence) | Change | Result |
|---|---|---|---|
| V1 | Course starter. 4 of 11 races ended in first-lap damage; 1 disqualified (dry two-compound rule); never more than 3 laps | — | Mean finish 6.16 |
| V2 | Both grid columns steered to the centre at the start; pit stop requested too late; speed cap 162 km/h | Hold grid lane, then blend; pit window from lap 1; wet waiver; cap 198 km/h | No first-lap damage; two races only 2 laps |
| V3 | Traffic rules contradicted each other (±2.5 m lanes but a 2.6–2.8 m clearance); stuck behind slow cars for 84% and 62% of two races | One 2.8 m clearance rule; pass 3.2 m beside the car ahead; keep the chosen side | Traffic delay down to 6.5 s per race; crashed at the Highland hairpin |
| V4 | Curvature extrapolated 15–30 m ahead made the car turn in early and run 8.6 m wide | Embedded track map; 0.1 s steering lead; full-lap braking profile; force-based pedals | 95th-percentile line error 3.0 → 0.8 m; sliding 23% → 3.7%; too slow (2 laps) |
| V5 | Acceleration capped at 5·grip (about 2.75 m/s² in the wet) | Allow up to 10·grip when stable; give way to lapping cars | Still 3 laps; 34–63% slower than the winner |
| V6 | Replays showed V5 used only 40–50% of the car's grip, braking and speed | Budgets raised to about 70% of what the field achieves; full throttle; grip trust | 25% slower than the winner (median); mean finish 5.63 |

### 2.2 V1 to V3: finishing the race

My first analysis covered 11 starter races and 199,187 decisions. Speed was not the first problem; reliability was. Four races ended with first-lap damage because both grid columns steered straight for the centre line, one race was disqualified for the dry two-compound rule, and no race reached four laps. V2 fixed the start, the pit timing and the wet tyre plan. It removed the first-lap crashes but introduced a traffic bug: the car could not get past a slow car in the middle of the road. The V2 tests had only checked that every action was legal, never that a pass actually happened, so for V3 I added closed-loop passing tests.

### 2.3 V3 to V4: one crash, traced frame by frame

V3 crashed alone at the 230 m hairpin in race 19 (Highland). The frame-by-frame trace showed why. The curvature estimate, extrapolated from 15 m and 30 m ahead, was wrong at the corner entry. The fixed 15 m steering look-ahead turned the car in early. The speed limit was released before the turn was finished, and on the third lap the car ran 8.6 m wide. V4 replaced the estimate with the exact public map. On the same corner, in heavier rain, the car then stayed within 0.84 m of its line, and sliding time fell from 23.3% to 3.7%.

### 2.4 V4 to V6: from safe to fast

V4 and V5 no longer crashed, but they finished only two or three laps. To see how much faster the car could go, I used the public replays, which contain 24 Hz telemetry for all ten cars. Across 21 races (about 3.8 million car frames), the field reached about 2.5 g of cornering and 2.6–3.0 g of braking in the dry, about 1.4 g of cornering in full rain, and about 92 m/s top speed. V5 used 1.1 g of cornering, 0.6 g of braking and topped out at its own 216 km/h cap. It almost never used full throttle. Its time loss was spread over the whole lap: on one Parkland lap it lost 9.6 s in corners, 10.3 s under braking and 12.3 s on the straights.

V6 therefore raised every budget at once (Table 2). The new dry cornering budget of 17 m/s² equals what the top three cars sustain at their 90th percentile in races without incidents.

<p class="tcap">Table 2: Main V5 → V6 changes.</p>

| Budget | V5 | V6 |
|---|---|---|
| Cornering | 10–12 m/s² | 17 m/s² (13 in hairpins) |
| Braking | 5.5 m/s² | 14 m/s² |
| Top speed | 60 m/s | 90 m/s |
| Acceleration | 5·grip | 12·grip, full throttle on straights |
| Wet grip loss | 0.45 | 0.55 |

I checked the new budgets in two ways. First, I compared V6's planned speed at the slowest point of every corner, in dry and in heavy rain (76 cases), with the fastest lap any incident-free car had driven there. With the old wet factor, V6 was faster than every clean lap in about half the Highland and Crossover corners in heavy rain, so I raised the wet grip loss from 0.45 to 0.55. After that change only four cases were above the fastest clean lap, each by less than 1 km/h. Second, I built a bicycle model of the car calibrated from the replays. It reproduced V5's real best laps to within 5–8%. In this model V6 was 15–25% faster on every circuit and in every weather (Figure 2), and it stayed on the road in all 36 runs. It also stayed on the road in 11 of 12 runs with grip set below V6's own plan, because the grip-trust factor slowed it down.

<figure><img src="figures/fig5_model_laps.png"><figcaption>Figure 2: Lap times in the calibrated model, V5 against V6.</figcaption></figure>

### 2.5 My role and the AI assistants

I set the direction of this project. I decided to make the car finish reliably before making it fast, which shaped V2 to V5. After V5 I noticed that my ranking was falling even though the car no longer crashed. I suspected the car had become too cautious, and instead of comparing it with my previous version I compared it with the whole field. That analysis led to V6. I also kept each change small enough to judge. For V3, I raced only the traffic fix and kept a proposed corner-throttle change as a separate experiment, and I never changed the car design. Every version was released by me: I reviewed the evidence and test results, uploaded and activated it, and checked in the next matches that it was really the version racing.

I used several AI coding assistants and gave each a clear job. A desktop assistant in my local environment worked on V1 to V5. A cloud-based assistant analysed the public replays and built V6. My private training logs stay on my own computer, so a separate local assistant checked those, and I passed the results between the two. When I moved work from one assistant to another, I had the previous one write a handover document (versions, hashes, rules learned, pitfalls, open questions). I reviewed it before passing it on. The git repository, with frozen versions, a written rationale per version and the tests, let any assistant continue from where the last one stopped. I treated their conclusions as claims to check: the handover said that V5's effect on the platform had not been verified, so I had the next assistant check it against replays before changing anything. That check found the 40–50% gap.

The assistants did most of the bulk work: log parsers, statistics over hundreds of thousands of observations, replay downloads, code drafts, the 148 regression tests, and first drafts of the version notes.

I took four lessons from this. First, ask for behavioural tests, not just interface tests: the V2 tests passed while the car could not overtake. Second, caution adds up. Each version added a reasonable-looking margin, and together they left the car at 40–50% of its capability. I only saw this by comparing with the whole field. Third, a local simulator needs real data behind it. Calibrating mine from replays, and checking it against my own lap times, made its V5-versus-V6 comparison useful. Fourth, decisions and evidence have to be written down; switching assistants worked because nothing important lived only in a conversation.

## 3. Results and reflection

### 3.1 Ranking trend

Figure 3 shows my finishing position in every match, taken from the platform's public match history. Single races vary a lot, but the average improved:

- V1 averaged 6.16 over 32 races.
- V2 averaged 5.82 over 11 races.
- V3–V5 dropped back to 6.13 over 23 races: V3 crashed, and V4 and V5 were too slow to finish four laps.
- V6 averaged 5.63 over 249 races, the best of all versions, and held that level from the first half of its period (5.67) to the second (5.60).

My platform rating rose from 1596.6 after the first starter races to about 1690 by the end of the competition. Overall the gain was about half a place per race (Table 3).

<figure><img src="figures/fig2_rank_trend.png"><figcaption>Figure 3: Finishing position per race (dots), 12-race moving average (line), and mean per version (right).</figcaption></figure>

<p class="tcap">Table 3: Finishing positions by version.</p>

| Period | Races | Mean | Median | Top 3 | 8th–10th |
|---|---|---|---|---|---|
| V1 (13–16 Nov) | 32 | 6.16 | 5.5 | 28% | 34% |
| V2 (16–17 Nov) | 11 | 5.82 | 7.0 | 27% | 27% |
| V3–V5 (17–19 Nov) | 23 | 6.13 | 7.0 | 17% | 26% |
| V6 (19 Nov – 15 Dec) | 249 | 5.63 | 6.0 | 21% | 23% |

### 3.2 Pace

The telemetry shows the improvement more clearly than the positions do. I compared all 21 V5 races I had analysed with 24 V6 races spread evenly over its period (Figures 4 and 5). The median best race lap went from 45.8% slower than the winner to 24.8%: Parkland improved from 63% to 27%, Highland from 47% to 22%, and Crossover from 34% to 27%. Top speed rose from 217 to 294 km/h, peak braking from 0.53 to 1.03 g, and the 99th-percentile cornering load from 0.87 to 1.00 g. V6 finished all four laps in 12 of 24 races, against 1 of 21 for V5, and every V6 qualifying lap was valid, including all ten on Highland, where V5 had failed four of seven. Neither version retired with damage, but V6 had more contacts (1.88 per race against 1.14), because a faster car meets more traffic.

<figure><img src="figures/fig3_lap_gap.png"><figcaption>Figure 4: How much slower my best race lap was than the winner's, per race.</figcaption></figure>

<figure><img src="figures/fig4_capability.png"><figcaption>Figure 5: Median values per race for my car (V5, V6) and the race winners.</figcaption></figure>

The weather made a large difference. In the dry (wetness below 0.3), V6 finished four laps in 7 of 8 races and was 19.9% off the winner, compared with 33.4% for V5. In heavy rain (wetness 0.75 and above), only 3 of 13 races reached four laps, and the gap was 33.4% (V5: 62.1%). Highland in the rain was the worst case: six races, a 29.7% gap, and only two or three laps each. This is the cost of the extra wet margin I chose in Section 2.4. It also explains why positions improved less than lap times: within the same number of laps the order is decided by time, so a car that is one lap short in the rain, or still 20% slower in the dry, finishes behind the cars that complete four fast laps.

### 3.3 Reflection

Three decisions worked well: fixing reliability before pace, which removed the first-lap crashes (V2) and the solo crash (V4); tying every log to a frozen version, so I always knew which code produced which result; and using the whole field as the benchmark for V6.

What I would do differently is move to the whole-field comparison much earlier. I spent V4 and V5 tuning a car that was safe but far too slow, because I was only comparing it with its own previous version. Three improvements I identified were never built. The first is an ERS and aero strategy: the winners harvest energy under braking, deploy it on straights, and use the low-drag mode for 14–49% of a lap. The second is a lighter fuel load: the winners carried 7–20 kg, while I carried 60. The third is an optimised racing line, since the winners cut 1–4 m towards the apex. I would also update the overtaking logic, which was written for a slower car.

The ranking numbers have a limit of their own: the field kept improving throughout the month, so a version's average position reflects other students' progress as well as mine. V3 and V4 each raced for only a few hours, so I grouped them with V5.

My next versions would add one change at a time, in this order: the ERS and aero strategy; about 14 kg of fuel with a fuel-aware low-fuel guard; an optimised racing line per circuit; and less restrictive overtaking. I would compare each against the previous version on the same circuit and in similar weather, using the replay comparison tool I built for V6.

## 4. Teamwork

My course team had one member, so I covered every role: analysing logs and replays, choosing what to change, writing and testing the driver, and packaging, uploading and monitoring each version. In practice I led a small human–AI team. I set the priorities, gave the assistants their tasks, combined their results, and was responsible for every version that raced (Section 2.5).

Working this way needed a disciplined process. Every version that raced is a git commit with a frozen copy under `baselines/`, and the tests for old versions read those copies, so a new version is never accidentally compared with itself. V6 was merged through a pull request that I reviewed. Each version also has a written note (`docs/`) with its evidence, its change, what was deliberately left unchanged, its tests and its known weaknesses. These notes let me, and any assistant I brought in, pick the work up again after a break. Releases followed a fixed routine: build the two-file ZIP with a manifest, test it in an empty directory, upload it, activate it, then confirm from the next replays that the new code is running. V6, for example, was confirmed by top speeds above V5's 216 km/h cap. Matches ran every two hours, so I planned my analysis around batches of 6 to 20 matches.

## Appendix A. Full V5 → V6 parameter changes

| Item | V5 | V6 |
|---|---|---|
| Cornering budget | 10 / 11 / 12 m/s² by curvature | 13 (radius < 20 m) / 17 m/s² |
| Braking budget | 5.5 m/s² | 14 m/s² |
| Brake execution limit | −8·grip | −18·grip |
| Top speed | 60 m/s (216 km/h) | 90 m/s (324 km/h) |
| Acceleration budget | 5·grip (10·grip when stable) | 12·grip; full throttle on stable straights |
| Wet grip loss | 0.45 | 0.55 |
| Online grip trust | — | 0.70–1.00, lowered by sliding |
| Steering, traffic, pits, design | — | unchanged |

## Appendix B. Testing and tools

V6 passes 148 unit and regression tests: 128 cover the frozen V1–V5, and 20 are new V6 tests. The new tests cover the action format, the budgets, the full-throttle conditions, the grip-trust factor, the replay corner check and full laps in the calibrated model. The submission is `agent.py` and `design.json` (65,251 bytes). It takes about 35 µs per decision, about 1.2 s of CPU per match.

The tools are in the repository:

- `tools/replay_analysis.py` downloads and compares public replays.
- `tools/feedback_v6.py` is the calibrated model.
- `report/collect_data.py` gathers the data for this report.
- `report/make_figures.py` draws the figures.
