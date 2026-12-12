# SiT Study 2 — Experiment C: morphology against model-side alternatives (experimental record)

2026-12-11. Native CPU MuJoCo 4.1 unless named. Strategies: S1/S2 F multi-CCD off (standard / calibrated), S3 F multi-CCD on, S5 W, S6 bump_s6 (the Experiment B candidate); S4 (hydroelastic) separate.

## C1 — normal stiffness sensitivity, every metric from the same setting

Script `sim/study2/expC_sensitivity.py`; data `report/SiT/data/study2_expC_sensitivity.json`. Settings: the Drake-calibrated time constant (S2-33 / Experiment B) scaled by 1/sqrt(f) for f = 0.5, 1, 2 (Study 0: depth ~ tau^2 at fixed damping ratio), and the training 12 ms. Achieved stiffness factor = ball depth at 5 N with the calibrated tau / ball depth at this tau. Normal: held-out RMS against Drake (S2-20 protocol). Tilt: vertical-CoP RMS against Drake (S2-36 measurands, block, +-0.25..4 deg, both axes, 2 and 5 N, ramped; valid of 40). Reliability: tilted rim (status per load), 5 N step final depth (ball, cube), squeeze of cube and cylinder at 5 N (max spin, max penetration, backing contact fraction).

**MuJoCo clamps the solref time constant at 2 x dt** (`refsafe`; 8.33 ms at 1/240 s): the F ball depth at 5 N is 0.4424 mm for every tau from 4.0 to 8.333 ms, 0.4512 at 8.5, 0.5204 at 10, 0.5981 at 12 ms. The Drake-calibrated tau of C, F and the flat box (5.6–8.5 ms, S2-20/S2-33) therefore ran at the 8.33 ms floor; their reported errors are what the clamped model achieved. The stiffness factors f = 2 (and f = 1 below the floor) are not reachable; the achieved factors span 0.74–1.19.

| Strategy | Setting | tau (ms) | Achieved factor | Normal held-out RMS (mm) | Tilt CoP RMS (mm) [valid/40] | Tilted rim | 5 N step final (ball, cube) mm | Squeeze: spin (rad/s), pen (mm), backing |
|---|---|---|---|---|---|---|---|---|
| F OFF | k0.5 | 9.4 | 0.90 | 0.357 | 3.28 [40] | 5 N fell_through | 0.49, 0.49 | 98.0, 5.74, 0.02 |
| F OFF | k1 | 6.6 | 1.00 | 0.305 | 3.28 [40] | 5 N fell_through | 0.44, 0.44 | 108.6, 5.68, 0.04 |
| F OFF | k2 | 4.7 | 1.00 | 0.305 | 3.28 [40] | 5 N fell_through | 0.44, 0.44 | 108.6, 5.68, 0.04 |
| F OFF | train12ms | 12.0 | 0.74 | 0.491 | 3.28 [40] | 5 N fell_through | 0.6, 0.6 | 105.5, 7.02, 0.78 |
| F ON | k0.5 | 9.4 | 0.90 | 0.145 | 1.40 [40] | 5 N fell_through | 0.49, 0.2 | 1.9, 0.45, 0.00 |
| F ON | k1 | 6.6 | 1.00 | 0.104 | 1.73 [40] | 5 N fell_through | 0.44, 0.16 | 1.7, 0.40, 0.00 |
| F ON | k2 | 4.7 | 1.00 | 0.104 | 1.73 [40] | 5 N fell_through | 0.44, 0.16 | 1.7, 0.40, 0.00 |
| F ON | train12ms | 12.0 | 0.74 | 0.239 | 1.29 [40] | 5 N fell_through | 0.6, 0.29 | 2.5, 0.63, 0.00 |
| W OFF | k0.5 | 25.4 | 0.87 | 0.899 | 0.93 [40] | 5 N fell_through | 8.04, 9.47 | 4.6, 2.49, 0.00 |
| W OFF | k1 | 18.0 | 1.00 | 0.112 | 0.48 [40] | 5 N fell_through | 0.95, 0.49 | 1.9, 0.78, 0.00 |
| W OFF | k2 | 12.7 | 1.12 | 0.258 | 0.83 [40] | 5 N held 1.01, 20 N held 1.34 | 0.81, 0.36 | 2.5, 0.70, 0.00 |
| W OFF | train12ms | 12.0 | 1.16 | 0.279 | 0.96 [40] | 5 N held 0.99, 20 N held 1.31 | 0.8, 0.32 | 2.1, 0.65, 0.00 |
| bump_s6 OFF | k0.5 | 24.9 | 0.86 | 0.231 | 0.63 [40] | 5 N fell_through | 7.72, 8.62 | 2.8, 1.15, 0.00 |
| bump_s6 OFF | k1 | 17.6 | 1.00 | 0.157 | 0.15 [40] | 5 N fell_through | 1.01, 0.61 | 2.0, 0.85, 0.00 |
| bump_s6 OFF | k2 | 12.4 | 1.17 | 0.310 | 0.72 [40] | 5 N held 2.07, 20 N held 2.47 | 0.89, 0.46 | 1.5, 0.71, 0.00 |
| bump_s6 OFF | train12ms | 12.0 | 1.19 | 0.324 | 0.81 [40] | 5 N held 2.04, 20 N held 2.38 | 0.88, 0.45 | 1.6, 0.69, 0.00 |

## C3/C4 — hydroelastic alternative and coupon-level cost

Script `sim/study2/expC_cost.py` (point: MuJoCo-Warp 4.1 from the coupon MJCF; block 16 x 16 x 8 mm with mass 5 N / g resting on the pad, pose held but for its height, Drake-calibrated tau, dt 1/240 s, nconmax 64, njmax 512; 60 warm-up steps, 120 steps replayed from a CUDA graph) and `sim/study2/hydro_profile.run` (Newton 1.9 hydroelastic, F with a cube pressed by its weight (5 N), 4 substeps of 1/240 s, SDF resolution and band as named, contact reduction on; separate processes). Data `report/SiT/data/study2_expC_cost.json`. GPU RTX 4070 Ti SUPER 16 GB. Memory: Warp's mempool high-water mark; for the point runs it accumulates across runs in one process and is not comparable per strategy.

| Strategy | Worlds | World-steps/s | Wall s per simulated s | Contacts per world | Note |
|---|---|---|---|---|---|
| point F OFF | 1024 | 4,266,449 | 0.058 | 1.0 | – |
| point F OFF | 4096 | 9,690,059 | 0.101 | 1.0 | – |
| point F ON | 1024 | 3,632,994 | 0.068 | 4.0 | – |
| point F ON | 4096 | 8,551,666 | 0.115 | 4.0 | – |
| point W OFF | 1024 | 2,772,868 | 0.089 | 10.0 | – |
| point W OFF | 4096 | 4,013,089 | 0.245 | 10.0 | – |
| point bump_s6 OFF | 1024 | 4,635,534 | 0.053 | 8.0 | – |
| point bump_s6 OFF | 4096 | 8,623,629 | 0.114 | 8.0 | – |
| hydroelastic F res64 band6 | 1024 | – | – | – | RuntimeError: Failed to allocate 2147483656 bytes on device  (same process as the point runs (mempool held); not used) |
| hydroelastic F res64 band6 | 4096 | – | – | – | RuntimeError: Failed to allocate 12884901888 bytes on device (same process as the point runs (mempool held); not used) |
| hydroelastic F res32 band1 | 1024 | – | – | – | RuntimeError: Failed to allocate 1073741828 bytes on device  |
| hydroelastic F res32 band1 | 4096 | – | – | – | RuntimeError: Failed to allocate 12884901888 bytes on device (same process as the point runs (mempool held); not used) |
| hydroelastic F res64 band0.006 | 256 | 9,090 | 6.8 | – | mempool 6829 MiB; GPU time: contact-surface generation 86%, solver 1.5%; cube depth 0.066 mm |
| hydroelastic F res64 band0.006 | 1024 | – | – | – | Failed to allocate 1073741828 bytes on device 'cuda:0' |
| hydroelastic F res32 band0.001 | 256 | 9,151 | 6.7 | – | mempool 6829 MiB; GPU time: contact-surface generation 86%, solver 1.5%; cube depth 0.066 mm |
| hydroelastic F res32 band0.001 | 1024 | – | – | – | Failed to allocate 1073741828 bytes on device 'cuda:0' |
