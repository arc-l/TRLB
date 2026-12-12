---
venue: IROS
year: 2023
repo: arc-l__TRLB
url: https://github.com/arc-l/TRLB
commit: 268fb50 (branch heteTORO; the clone's checkout stays on main 447ed45 = ICRA 2022 code)
paper: Effectively Rearranging Heterogeneous Objects on Cluttered Tabletops
languages: Python
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/run_hete_benchmark.py
base_image: python:3.8-slim-bullseye
gpu_required: "no"
data: bundled (heteTORO instances JSONs, RAND = random_general, SQ = Klotski_blocks_2large; fetched with the branch tarball)
demo: headless benchmark of TBM/ETBM/RBM/ERBM/MCTS/EMCTS on 3 bundled RAND and SQ instances (n=20, rho=0.3, PP objective) plus RBM/ERBM/MCTS/EMCTS with the TI objective (RAND rho=0.3 n=20); every plan is replayed and checked for collisions; extra dense run at rho=0.4
run_command: docker build --progress=plain -t osrr/arc-l__trlb:demo-iros2023 . && docker run --rm --name osrr_trlb_hete osrr/arc-l__trlb:demo-iros2023
result: success
result_detail: "rho=0.3 n=20: PP 33/36 solved (RAND 18/18, 1.13-1.23 x n actions, 0.7-4 s; SQ 15/18), TI 12/12 (ERBM impedance 172 vs RBM 187, EMCTS 187 vs MCTS 205); rho=0.4 n=20 (180 s limit): RAND 18/18 (1.5-1.8 x n, 17-72 s), SQ 14/18 (TBM 1/3 vs ETBM 3/3); 0 invalid plans; PASS"
fixes: heteTORO branch fetched as a GitHub tarball at 268fb50 inside the Dockerfile (clone left on main); setup.py skipped (pip._internal), requirements pinned for Python 3.8 + undeclared deps pandas, opencv-python-headless, wrapt_timeout_decorator; pybullet/animation code not imported; new headless benchmark/validator (upstream scripts are hard-coded loops with 600 s timeouts and matplotlib/pybullet animations); per-instance timeout via killed forked child; image tagged demo-iros2023 to avoid clobbering the ICRA 2022 image of the same repo
image_size: 519 MB
build_minutes: 2
work_minutes: 65
date: "2026-12-06"
---

## Summary
The IROS 2023 code (HeTORI: heterogeneous objects with object-dependent weights) is on branch `heteTORO` of arc-l/TRLB (commit 268fb50). This clone stays on `main` (the ICRA 2022 code, replicated separately). The Dockerfile downloads the heteTORO tarball at the pinned commit, and the build context contains only `docker/`. The code is pure Python and CPU-only, and it needs no licensed solver (the Gurobi dependency of the ICRA 2022 branch is gone). The default container benchmarks all six planners of the paper on bundled RAND and SQ instances, under the PP objective (number of actions) and the TI objective (task impedance). It replays every returned plan with shapely and checks it. The default demo takes about 2.5 minutes on 3 processes. All plans were valid, and the qualitative claims (weighted variants are faster and/or better in SQ, and better under TI) show up on this small sample.

## Repository
- Branch heteTORO, `hetrogenous_objects/`:
  - `TRLB/`: TBM, RBM (bidirectional search tree, lazy buffer sampling).
  - `Vertex_Weighted_TRLB/`: ETBM, ERBM (weighted FVS DP and weighted DFS-DP).
  - `Python_MCTS/`: MCTS; `heuristic=2` puts the weight in the exploration term, which is the paper's EMCTS for PP.
  - `Modified_Rewards_Python_MCTS/`: the reward is the sum of weights at goal (EMCTS for TI).
  - `tools/util.get_arrangements(..., flag='coll'|'effort')`: HeCP weights or area-based TI weights.
  - `instances/`: 50 instances per (label, rho, n).
- `run_experiments.py`: `batch_run_tests` calls the recorders, with a 600 s timeout and CSV output. Its `example()` exits after showing a matplotlib figure. `run_demo.py` runs a YCB example with matplotlib and pybullet animation.
- Mapping to the paper: RAND = `random_general` (cuboids and ellipses), SQ = `Klotski_blocks_2large` (2 large and 18 small squares, area ratio 9:1).

## Steps
1. Cloned `--branch heteTORO` into the scratch dir to read the code (HEAD 268fb50) and read the arXiv version of the paper (2306.14240v2). The paper's experiments use 50 instances, a 600 s limit, n = 20-40 and rho = 0.2-0.4.
2. Dependencies:
   - The README says Python 3.8. requirements.txt pins numpy 1.17.4, matplotlib 3.1.2, Shapely 1.8.4 and ujson 5.5.0.
   - The code also imports pandas, cv2 (polygon areas in `tools/general_objects.py`) and wrapt_timeout_decorator, which are not declared.
   - pybullet and pybullet_object_models are only imported by the animation and model-generation code. I did not install them, and the benchmark does not import that code.
   - Everything installs from wheels; the build takes about 1-2 minutes and the image is 519 MB.
3. Image tag: my first build used `osrr/arc-l__trlb:demo`, which took over the tag of the ICRA 2022 image (same repo folder name). I retagged mine as `:demo-iros2023` and rebuilt the ICRA image from its own clone (cached, identical 251 MB image) to restore `:demo`.
4. Wrote `docker/run_hete_benchmark.py`:
   - It loads instances with the upstream `get_arrangements` (HeCP weights for PP, effort weights for TI) and calls the planners as `run_experiments.run_tests` does (MCTS: UCB 0.3, 'bv' collision checker, fineness 20, depth 4, interval 1).
   - Each instance runs in a forked child that is killed at the timeout, with at most 3 at a time.
   - Each plan is replayed: picks must match the current poses, every placement must lie inside 1000x1000 with no polygon overlap, and the final state must be the goal.
   - It reports success, plan length / n, cost and time.
5. First try at rho=0.4 with a 60 s limit: only RBM and ERBM finished within 60 s (RBM took 47 s). Dense instances take tens of seconds on this CPU, which is consistent with the 10^1-10^2 s in Fig. 5. So the default demo uses rho=0.3 with 120 s, and a separate dense run used rho=0.4 with 180 s.

## Result
Default demo (`docker run --rm --name osrr_trlb_hete osrr/arc-l__trlb:demo-iros2023`, 2m39s, 3 instances per cell, 120 s limit):
```
[demo] RAND rho=0.3 n=20 PP TBM   success 3/3  len 1.13 x n  cost 22.7  time 1.24s
[demo] RAND rho=0.3 n=20 PP ETBM  success 3/3  len 1.13 x n  cost 22.7  time 0.82s
[demo] RAND rho=0.3 n=20 PP RBM   success 3/3  len 1.15 x n  cost 23.0  time 0.66s
[demo] RAND rho=0.3 n=20 PP ERBM  success 3/3  len 1.15 x n  cost 23.0  time 0.89s
[demo] RAND rho=0.3 n=20 PP MCTS  success 3/3  len 1.23 x n  cost 24.7  time 3.81s
[demo] RAND rho=0.3 n=20 PP EMCTS success 3/3  len 1.20 x n  cost 24.0  time 4.08s
[demo] SQ   rho=0.3 n=20 PP TBM   success 2/3  len 1.20 x n  cost 24.0  time 0.76s  (timeouts 1)
[demo] SQ   rho=0.3 n=20 PP ETBM  success 3/3  len 1.20 x n  cost 24.0  time 0.36s
[demo] SQ   rho=0.3 n=20 PP RBM   success 3/3  len 1.25 x n  cost 25.0  time 1.91s
[demo] SQ   rho=0.3 n=20 PP ERBM  success 3/3  len 1.20 x n  cost 24.0  time 0.22s
[demo] SQ   rho=0.3 n=20 PP MCTS  success 2/3  len 1.40 x n  cost 28.0  time 3.98s  (timeouts 1)
[demo] SQ   rho=0.3 n=20 PP EMCTS success 2/3  len 1.20 x n  cost 24.0  time 2.41s  (timeouts 1)
[demo] solved 33/36 with validated plans; invalid/error 0
[demo] RAND rho=0.3 n=20 TI RBM   success 3/3  len 1.15 x n  cost 186.7  time 0.74s
[demo] RAND rho=0.3 n=20 TI ERBM  success 3/3  len 1.15 x n  cost 172.2  time 0.16s
[demo] RAND rho=0.3 n=20 TI MCTS  success 3/3  len 1.23 x n  cost 205.4  time 3.72s
[demo] RAND rho=0.3 n=20 TI EMCTS success 3/3  len 1.18 x n  cost 187.1  time 4.89s
[demo] solved 12/12 with validated plans; invalid/error 0
[demo] RESULT: PASS
```
Dense run (rho=0.4, n=20, 3 instances, 180 s limit, 3 processes, about 17 min):
```
RAND TBM 3/3 1.65xn 71.9s | ETBM 3/3 1.68xn 30.9s | RBM 3/3 1.52xn 17.3s | ERBM 3/3 1.77xn 19.6s | MCTS 3/3 1.75xn 58.4s | EMCTS 3/3 1.72xn 64.1s
SQ   TBM 1/3 1.30xn 20.0s  | ETBM 3/3 1.30xn 15.3s | RBM 3/3 1.60xn 23.7s | ERBM 3/3 1.47xn 2.4s  | MCTS 2/3 1.35xn 2.6s  | EMCTS 2/3 1.40xn 3.6s
solved 32/36 with validated plans; invalid/error 0
```

**Comparison with the paper** (values from the text; the per-cell values are only in plots). The paper uses 50 instances per point and 600 s; this run uses 3 instances and 120-180 s, so these are indications only.
- SQ rho=0.4 n=20. Paper: "ETBM effectively increases the success rate from 16% to 72%", and "ERBM ... success rate around 15% higher than RBM" with 5-7 % shorter plans. Here, TBM solved 1/3 and ETBM 3/3; ERBM's plans were about 8 % shorter than RBM's (1.47 vs 1.60 x n) and it was about 10x faster. Both RBM and ERBM solved 3/3. Consistent.
- RAND rho=0.4 n=20. Paper: ETBM gives 7.8 % better quality in 52 % of TBM's time, and both reach 98 % success. Here, ETBM took 43 % of TBM's time (31 vs 72 s), but the plans were not shorter (1.68 vs 1.65 x n). The paper reports an ERBM advantage mainly at n=40; at n=20 ERBM was not better than RBM here.
- RAND rho=0.3. Plans are close to n (1.13-1.23 x n), all methods succeed and the TRLB variants are faster than MCTS, consistent with Fig. 7.
- TI objective, RAND n=20 (the paper uses rho=0.3 and n=20-40 in Fig. 9, reporting a 1-7 % impedance reduction). Here ERBM was 7.8 % lower than RBM and EMCTS 8.9 % lower than MCTS. Consistent.
- Sample size is tiny (3 instances), and the results are stochastic.

## How to reproduce
```
git clone -b osrr-replication-iros2023 https://github.com/OpenSourceRoboticsRepos/arc-l__TRLB.git
cd arc-l__TRLB
docker build --progress=plain -t osrr/arc-l__trlb:demo-iros2023 .
docker run --rm --name osrr_trlb_hete -v $PWD/out:/tmp/hete_results osrr/arc-l__trlb:demo-iros2023
# dense setting / custom runs
docker run --rm --name osrr_trlb_hete -e DEMO_PP_DENSITY=0.4 -e DEMO_TIMEOUT=180 osrr/arc-l__trlb:demo-iros2023
docker run --rm --name osrr_trlb_hete osrr/arc-l__trlb:demo-iros2023 python /opt/docker/run_hete_benchmark.py \
  --scenario SQ:0.4:30:PP --methods ERBM,EMCTS --instances 5 --timeout 300 --jobs 3
```

## Limitations / notes

- **Fork branch:** this repository folder is shared with the ICRA 2022 TRLB paper (same fork, OpenSourceRoboticsRepos/arc-l__TRLB). The ICRA 2022 replication is on branch `osrr-replication` (with its GHCR image); this IROS 2023 (heteTORO) replication is on branch `osrr-replication-iros2023`, without a GHCR workflow (it would overwrite the ICRA image); build it locally as `osrr/arc-l__trlb:demo-iros2023`.
- The clone's working tree is the ICRA 2022 code. The IROS 2023 code is only in the image, downloaded at 268fb50, and the build needs GitHub access.
- n=30/40, 50 instances and 600 s were not run because of time (each dense instance takes 10-150 s on CPU). The real-robot experiments (UR-5e) are not replicable.
- Mapping of methods to code is my reading of the code. For PP, EMCTS is `Python_MCTS` with heuristic 2, i.e. (1+w_i)C with weights normalized to max 1, where the paper writes C(1+w_i/sum w). For TI, EMCTS is `Modified_Rewards_Python_MCTS`.
- The pybullet/matplotlib animations and the YCB `run_demo.py` were not run (they are interactive and pybullet is not installed).
- The image tag `osrr/arc-l__trlb:demo-iros2023` deviates from the standard `:demo` because the ICRA 2022 replication of the same repo folder name already uses it.
