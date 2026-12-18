<h1>AGX Formula Racing: Strategy and Iteration Report</h1>
<div class="subtitle">COMP7608A Large Language Model, Racing game, solo team (PyZ)</div>

## 1. Strategy

My final submission is V6. It is a rule-based driver that runs every time the platform sends an observation, which is 30 times per second. Each time, the driver first works out which circuit it is on and looks up a speed profile I calculated in advance. Then it adjusts the target speed for other cars, steers, sets the throttle and brake, and decides whether to pit (Figure 1). A grip estimate, some safety checks and the tyre rules are used by all of these steps.

<figure><img src="figures/fig1_pipeline.png"><figcaption>Figure 1: Structure of the V6 driver.</figcaption></figure>

### 1.1 Speed profile

The driver recognises the circuit from `track_length_m`. To make sure it has the right map, it compares the first three curvature values in the live preview with the public map data that I copied into the code. If they do not match within 1.2×10⁻⁴ m⁻¹, the driver stops using the map and falls back to a slower planner that only uses the preview.

For each circuit I calculated a speed limit about every 2 m, for eight different distances from the centre line (0 to 7 m). The limit at each point is the corner speed √(a_lat/|k|), where k is the curvature, and I also ran the braking constraint v² ≤ v_next² + 2·a_brake·ds backwards around the lap. I ran this backward pass twice so that braking before the start/finish line is also handled. While driving, the target speed is the lower of the limit at the car's position and the limit 0.2 s ahead, and it is never above 90 m/s.

All the acceleration limits are multiplied by one grip factor:

<p class="eq">grip = (1 − 0.55·wetness) · max(0.65, 1 − 0.4·tyre_wear) · grip_trust</p>

### 1.2 Steering

For steering I used the simple bicycle-model angle atan(3.4·k) and added feedback for heading error and distance from the line. The curvature is taken 0.1 s ahead (at most 4 m) and adjusted for how far the car is from the centre. I wanted to know if the 3.4 m wheelbase was right, so I checked it with the public replays. In about 575,000 frames from all cars, the steering angle divided by 3.4 × path curvature was between 1.01 and 1.04 for lateral loads from 0.2 g up to 2.6 g. So the car barely understeers, and the same formula still works when cornering hard.

### 1.3 Throttle and brake

The platform tells each car its drive force for each ERS mode, its effective mass, drag, rolling resistance and maximum brake force, and the map gives the slope. I used these to turn a wanted acceleration into an exact throttle or brake value. The wanted acceleration is 1.6 × (target − speed) plus the slope of the speed profile. It is limited to 12·grip·√(1 − u²), where u is how much of the grip is already used for cornering. One extra rule in V6: if the car is stable on a nearly straight road and more than 2 m/s below its target, it just uses full throttle.

### 1.4 Traffic

At the start, the car keeps its grid lane for 80 m and then moves to the centre over the next 300 m. It does not try to overtake in the first 380 m. When it is behind another car, it keeps a gap that gets bigger with speed, rain and closing speed. To overtake, it picks a lane 3.2 m to the side of the car in front. It only starts if the next 150 m is straight and no visible car is in the way during the whole lane change. Once it has picked a side, it stays there through the next corner. When a faster car is about to lap me, the driver checks the lap count together with the track position, because the lap count alone can be wrong near the finish line. It then moves over early on a straight, and never across a car that is already next to it.

### 1.5 Safety checks and pit stops

The target speed is reduced if the car is more than 1.5 m off its line, close to the edge of the road, or low on fuel. It is also reduced when the car is pointing the wrong way: above 0.30 rad of heading error the target is at most 10 m/s, and above 0.60 rad at most 5 m/s. After a slide, the driver waits 0.75 s before giving extra power again.

I also added a grip-trust value in V6. While the car slides in a corner or under braking, it goes down by 0.15 per second, to a minimum of 0.70. When the car is not sliding, it slowly comes back up by 0.01 per second. The idea is that if a race has less grip than I planned for, the car slows itself down instead of going off.

For pit stops, a dry race needs two different dry tyre compounds, so the driver asks for a stop from lap 1, within 200 m before the pit entry. If it sees rain during the race, it skips this stop.

### 1.6 Car design

I used the course example car in every version: wings 20/22, 60 kg of fuel, 40 kg of ballast and soft tyres at the start. I did this on purpose so that each new version only tested the driver code. Later, the replays showed that the car setup was not the main difference between drivers. In 21 races I looked at, 50 of the 57 top-three cars had the same front wing as the example, and 10 of them also started with the full 60 kg of fuel. Fuel load is the main car setting I never tried (Section 3.3).

## 2. Iteration and AI use

### 2.1 How I iterated

I used the same process for every version. After a batch of races I downloaded my logs, and from V5 on I also downloaded the public replays. First I checked that each log was complete, using the row count, byte count and SHA-256 written at the end of the file. Then I checked which version had actually raced by running the saved copy of that version on the recorded observations and comparing its actions with the recorded ones. For races 19 and 20, all 20,192 and all 30,655 actions matched. After that I looked for where things went wrong, changed one thing, tested it, uploaded and activated the new version, and watched the next races. Table 1 shows what each version changed.

<p class="tcap">Table 1: What each version fixed and what happened.</p>

| Version | Problem found | Change | Result |
|---|---|---|---|
| V1 | Course starter. 4 of 11 races ended with damage on lap 1; 1 disqualified for the tyre rule; never more than 3 laps | (none) | Mean finish 6.16 |
| V2 | Both grid columns drove to the centre at the start; pit stop asked too late; speed cap 162 km/h | Keep grid lane, then move over; pit from lap 1; skip stop in rain; cap 198 km/h | No more lap 1 crashes, but two races only 2 laps |
| V3 | Overtaking rules did not fit together (±2.5 m lanes but 2.6–2.8 m clearance); stuck behind slow cars for 84% and 62% of two races | One 2.8 m clearance rule; pass 3.2 m beside the other car; keep the chosen side | Time stuck in traffic down to 6.5 s per race, but crashed at the Highland hairpin |
| V4 | Curvature guessed from 15–30 m ahead, so the car turned in early and ran 8.6 m wide | Real track map in the code; 0.1 s steering lead; braking plan for the whole lap; force-based pedals | 95th-percentile distance from line 3.0 → 0.8 m; sliding 23% → 3.7%; but too slow (2 laps) |
| V5 | Acceleration limited to 5·grip (about 2.75 m/s² in the wet) | Up to 10·grip when stable; let lapping cars pass | Still 3 laps; 34–63% slower than the winner |
| V6 | Replays showed V5 only used 40–50% of the car's grip, braking and speed | All limits raised to about 70% of what other cars reach; full throttle; grip trust | 25% slower than the winner (median); mean finish 5.63 |

### 2.2 V1 to V3: getting to the finish

I started by looking at 11 races with the starter code (199,187 decisions). The main problem was not speed but finishing at all. Four races ended with damage on the first lap, because both rows of the grid steered straight to the centre line at the same time. One race was disqualified because the car never changed tyres, and no race reached four laps. V2 fixed the start, the pit timing and the rain tyre plan, and the first-lap crashes stopped. But it also brought a new bug: the car could not get past a slow car driving in the middle of the road. My V2 tests only checked that the actions were valid. They never checked that an overtake actually worked, so for V3 I added tests that drive a full pass.

### 2.3 V3 to V4: one crash, studied frame by frame

In race 19 on Highland, V3 crashed on its own at the hairpin at 230 m. I went through the log frame by frame. The curvature was estimated from points 15 m and 30 m ahead, and this estimate was wrong at the corner entry. The steering also looked a fixed 15 m ahead, so the car turned in too early. Then the speed limit was lifted before the corner was finished, and on the third lap the car went 8.6 m wide. V4 used the exact public map instead. On the same corner, in even wetter conditions, the car then stayed within 0.84 m of its line, and sliding time dropped from 23.3% to 3.7%.

### 2.4 V4 to V6: making it fast

V4 and V5 did not crash anymore, but they only finished two or three laps, so I needed to find out how fast the car could really go. The platform has public replays with data for all ten cars at 24 Hz, so I used those. In 21 races (about 3.8 million car frames), the other cars reached about 2.5 g in corners and 2.6–3.0 g under braking in the dry, about 1.4 g in corners in full rain, and around 92 m/s top speed. My V5 only used 1.1 g in corners and 0.6 g of braking, and it stopped at its own 216 km/h limit. It also almost never used full throttle. The lost time was everywhere on the lap: on one Parkland lap it lost 9.6 s in corners, 10.3 s under braking and 12.3 s on straights.

So in V6 I raised all the limits together (Table 2). The new dry cornering limit of 17 m/s² is the same as the 90th percentile of what the top three cars use in races where they had no incidents.

<p class="tcap">Table 2: Main changes from V5 to V6.</p>

| Limit | V5 | V6 |
|---|---|---|
| Cornering | 10–12 m/s² | 17 m/s² (13 in hairpins) |
| Braking | 5.5 m/s² | 14 m/s² |
| Top speed | 60 m/s | 90 m/s |
| Acceleration | 5·grip | 12·grip, full throttle on straights |
| Wet grip loss | 0.45 | 0.55 |

I tested the new limits in two ways. First, I compared V6's planned speed at the slowest point of each corner with the fastest lap any car drove there without an incident. I did this for every corner in dry and heavy rain, 76 cases in total. With the old rain factor, V6 would have been faster than every clean lap in about half the Highland and Crossover corners in heavy rain. Because of this I changed the rain factor from 0.45 to 0.55. After the change, only four cases were above the fastest clean lap, and each by less than 1 km/h. Second, I made a simple bicycle model of the car and set its limits from the replay data. It got V5's real best laps right to within 5–8%. In this model V6 was 15–25% faster on every track and in every weather (Figure 2), and it stayed on the road in all 36 runs. When I made the model's grip lower than what V6 plans for, V6 still stayed on the road in 11 of 12 runs, because the grip-trust value slowed it down.

<figure><img src="figures/fig5_model_laps.png"><figcaption>Figure 2: Lap times of V5 and V6 in my calibrated model.</figcaption></figure>

### 2.5 My role and the AI assistants

I made the main decisions in this project. At the beginning I decided that the car should first finish races reliably and only then get faster, and this is what V2 to V5 were about. After V5, I saw that my ranking was going down even though the car did not crash anymore. I thought the car had become too careful, so instead of comparing it with my previous version, I compared it with all the other cars. That is how I found the problems that V6 fixed. I also tried to keep each change small, so that I could tell what it did. For example, in V3 an assistant suggested both a traffic fix and a change to corner throttle, but I only raced the traffic fix and kept the other one as a separate test. I also never changed the car design. Every version was released by me: I read the evidence and test results, uploaded the code, activated it, and checked in the next races that it was really running.

I worked with several AI coding assistants and gave each of them a specific job. A desktop assistant on my own computer helped with V1 to V5. A cloud-based assistant analysed the public replays and wrote V6. Because my private training logs are only on my computer, I used a separate local assistant to check them, and I passed the results between the two. When I moved the work to a new assistant, I asked the old one to write a handover document with the versions, hashes, rules we had learned, mistakes to avoid and open questions. I read it before giving it to the next one. The git repository, with saved copies of every version, a note for each version and the tests, meant that any assistant could carry on from where the previous one stopped. I also did not just accept what the assistants said. For example, the handover said that V5's effect on the platform had not been checked yet, so I had the next assistant check it with the replays before changing anything. That check is what showed the 40–50% gap.

The assistants did a lot of the routine work: writing log parsers, running statistics over hundreds of thousands of observations, downloading replays, drafting code, writing the 148 tests and writing first drafts of the version notes.

I learned four things from working like this. First, tests should check behaviour, not only the output format. The V2 tests all passed even though the car could not overtake. Second, being careful adds up. Every version added a safety margin that looked sensible on its own, but together they left the car at only 40–50% of what it could do. I only noticed this when I compared my car with everyone else's. Third, a local simulator is only useful if it is based on real data. Mine became useful after I set its limits from the replays and checked it against my own lap times. Fourth, decisions and evidence need to be written down. Changing assistants worked only because nothing important was kept just in a chat.

## 3. Results and reflection

### 3.1 Ranking trend

Figure 3 shows my finishing position in every race, taken from the platform's public match history. Single results jump around a lot, but the average got better:

- V1 averaged 6.16 over 32 races.
- V2 averaged 5.82 over 11 races.
- V3 to V5 went back to 6.13 over 23 races, because V3 crashed and V4 and V5 were too slow to finish four laps.
- V6 averaged 5.63 over 249 races, the best of all my versions. It was about the same in the first half of its period (5.67) and the second half (5.60).

My platform rating also went up, from 1596.6 after the first starter races to about 1690 at the end of the competition. Overall, V6 finished about half a place higher per race than V3 to V5 (Table 3).

<figure><img src="figures/fig2_rank_trend.png"><figcaption>Figure 3: My finishing position in each race (dots), the 12-race moving average (line) and the mean for each version (right).</figcaption></figure>

<p class="tcap">Table 3: Finishing positions by version.</p>

| Period | Races | Mean | Median | Top 3 | 8th–10th |
|---|---|---|---|---|---|
| V1 (13–16 Nov) | 32 | 6.16 | 5.5 | 28% | 34% |
| V2 (16–17 Nov) | 11 | 5.82 | 7.0 | 27% | 27% |
| V3–V5 (17–19 Nov) | 23 | 6.13 | 7.0 | 17% | 26% |
| V6 (19 Nov – 15 Dec) | 249 | 5.63 | 6.0 | 21% | 23% |

### 3.2 Pace

The improvement is easier to see in the telemetry than in the positions. I compared the 21 V5 races I had analysed with 24 V6 races spread over the V6 period (Figures 4 and 5). The median best race lap went from 45.8% slower than the winner to 24.8% slower. By track, Parkland improved from 63% to 27%, Highland from 47% to 22% and Crossover from 34% to 27%. Top speed went up from 217 to 294 km/h, peak braking from 0.53 to 1.03 g, and the 99th-percentile cornering load from 0.87 to 1.00 g. V6 finished all four laps in 12 of 24 races, while V5 did it in only 1 of 21. All V6 qualifying laps were valid, including all ten on Highland, where V5 had failed four out of seven. Neither version was retired because of damage, but V6 had more contacts (1.88 per race compared with 1.14), probably because a faster car runs into more traffic.

<figure><img src="figures/fig3_lap_gap.png"><figcaption>Figure 4: How much slower my best race lap was than the winner's, for each race.</figcaption></figure>

<figure><img src="figures/fig4_capability.png"><figcaption>Figure 5: Median values per race for my car (V5 and V6) and for the race winners.</figcaption></figure>

The weather made a big difference. In dry races (wetness below 0.3), V6 finished four laps in 7 of 8 races and was 19.9% slower than the winner, compared with 33.4% for V5. In heavy rain (wetness 0.75 or more), only 3 of 13 races reached four laps, and the gap was 33.4% (V5: 62.1%). The worst case was Highland in the rain: six races, a 29.7% gap, and only two or three laps each time. This is the price of the extra rain margin I added in Section 2.4. It also explains why my positions improved less than my lap times. When two cars complete the same number of laps, the faster one finishes ahead, so being one lap short in the rain, or still 20% slower in the dry, still puts me behind the cars that do four fast laps.

### 3.3 Reflection

Some of my choices worked well. Fixing reliability first got rid of the first-lap crashes (V2) and the solo crash (V4). Checking which version produced every log meant I always knew which code gave which result. Comparing my car with the whole field was what finally made V6 much faster.

If I did this again, I would compare against the other cars much earlier. I spent V4 and V5 improving a car that was safe but far too slow, because I was only comparing it with my own previous version. There were also some ideas I found in the replays but never built. The winners recharge the battery when braking, use it on the straights, and turn on the low-drag mode for 14–49% of a lap, while my car hardly used these modes. They also carried only 7–20 kg of fuel, while I carried 60 kg, and they cut 1–4 m towards the inside of corners, while my car mostly stayed on the centre line. My overtaking logic also still needed updating for a faster car.

If I had more time, I would add these one at a time: first the energy and aero modes, then about 14 kg of fuel with a smarter low-fuel check, then a racing line for each track, and finally easier overtaking rules. I would compare each new version with the previous one on the same track and in similar weather, using the replay tool I wrote for V6.

## 4. Teamwork

I was the only member of my course team, so I did all the jobs myself: analysing logs and replays, deciding what to change, writing and testing the code, and building, uploading and monitoring each version. In practice it was a small team of me and the AI assistants. I set the priorities, gave the assistants their tasks, put their work together, and was responsible for every version that raced (Section 2.5).

Working like this needed a clear process. Every version that raced has its own git commit and a saved copy in `baselines/`. The tests for old versions use these copies, so a new version can never be compared with itself by mistake. V6 was merged through a pull request that I reviewed. Each version also has a note in `docs/` that explains the evidence, the change, what I chose not to change, the tests and the known problems. These notes made it easy for me, and for any assistant, to pick up the work again after a break. For each release I followed the same steps: build the two-file ZIP with a manifest, test it in an empty folder, upload it, activate it, and then check in the next replays that the new code was really running. For V6, I could see this because the top speed was above V5's 216 km/h limit. Races ran every two hours, so I usually analysed them in batches of 6 to 20.

## Appendix A. All V5 → V6 parameter changes

| Item | V5 | V6 |
|---|---|---|
| Cornering limit | 10 / 11 / 12 m/s² by curvature | 13 (radius < 20 m) / 17 m/s² |
| Braking limit | 5.5 m/s² | 14 m/s² |
| Brake command limit | −8·grip | −18·grip |
| Top speed | 60 m/s (216 km/h) | 90 m/s (324 km/h) |
| Acceleration limit | 5·grip (10·grip when stable) | 12·grip; full throttle on stable straights |
| Wet grip loss | 0.45 | 0.55 |
| Grip trust | (none) | 0.70–1.00, lowered by sliding |
| Steering, traffic, pits, car design | (unchanged) | (unchanged) |

## Appendix B. Testing and tools

V6 passes 148 unit and regression tests. 128 of them test the saved versions V1 to V5, and 20 are new tests for V6. The new tests check the action format, the new limits, when full throttle is used, the grip-trust value, the corner check against the replays, and full laps in the model. The submission contains only `agent.py` and `design.json` (65,251 bytes). One decision takes about 35 µs, so a whole race uses about 1.2 s of CPU.

These tools are in the repository:

- `tools/replay_analysis.py` downloads and compares public replays.
- `tools/feedback_v6.py` is the calibrated model.
- `report/collect_data.py` collects the data for this report.
- `report/make_figures.py` draws the figures.
