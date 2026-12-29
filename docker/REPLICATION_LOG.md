---
venue: RAL
year: 2024
repo: Kshitizbansal__shenron-radar-simulator
url: https://github.com/Kshitizbansal/shenron-radar-simulator
commit: 8d67c62
paper: "SHENRON - Scalable, High Fidelity and EfficieNt Radar SimulatiON"
languages: Python
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/demo/ (4 Python files)
base_image: python:3.10-slim-bookworm
gpu_required: optional
data: "synthetic scene in the demo; 194 released lidar frames downloaded for the analysis (README's Google Drive folder, 0.4 GB, no licence stated)"
demo: "CPU, offline, 16 s: point targets, reflection curves and a synthetic street scene through the authors' unmodified functions"
run_command: "docker build -t osrr/kshitizbansal__shenron-radar-simulator:demo . && docker run --rm --init --network none osrr/kshitizbansal__shenron-radar-simulator:demo"
result: partial
result_detail: "The released program does not start (NameError); with the names supplied from outside it places 56/56 point targets within 0.31 m and 0.19 deg, and the released car frames give the shape of Fig. 6 (peak near 90 deg, specular part +7.0 dB at the peak); no real radar data are released, so the paper's comparison with real radar cannot be tested; the code's reflection function is not the paper's"
fixes: "float64 and int32 supplied through builtins; NVML and torch.cuda.device stubbed when there is no GPU; Dash kept at 2.18.2; no upstream file changed"
image_size: 7.7 GB
build_minutes: 8
work_minutes: 33
date: "2026-12-30"
---
## Summary
SHENRON turns a semantic lidar cloud into raw FMCW radar data. The code as released stops at the first import. After supplying two missing names it runs, and its signal generator is correct for point targets. On the 194 released frames (a car driving one circle, then parked) it reproduces the shape of the simulated curves of Fig. 6. The main result, agreement with real radar (Fig. 5, correlation 0.8433; Tables II to IV), cannot be tested: no real radar data are public. The released reflection function differs from equations (2)-(3) and Table I, and it drops about half of the specular points.
## Repository
Dash GUI (`main.py`), `run_lidar` (`src/lidar.py`), reflection model (`Sceneset.get_loss`), PyTorch signal generator (`heatmap_gen`). Licence: UC Regents text (educational, research and non-profit use), although the README says MIT. The requirements list omits PyTorch, open3d, mat4py, pynvml, scipy and dash-bootstrap-components.
## Steps
1. Criterion (C1 to C4 below) written before the first run, one later amendment on noise. The first build failed because the PyTorch index offers one dependency only as source (fixed by the install order).
2. `python main.py`: `NameError: name 'float64' is not defined` (`src/ConfigureRadar.py`, numba import commented out). With both names supplied the GUI answers (HTTP 200). `run_lidar` then fails without a GPU: `NVMLError_LibraryNotFound`. With an unpinned install (Dash 4.5.2) `app.run_server` raises `ObsoleteAttributeException`.
3. The authors' functions were called unchanged for everything below. The car's position, its heading (rectangle fit, quarter turn from its path) and the analysis are mine.
## Result
| Criterion | Outcome |
|---|---|
| C1 point targets, 3 to 145 m, -60 to 60 deg | pass without noise: 56/56, worst 0.31 m and 0.19 deg. With the authors' noise 49/56: one metal point at 145 m is weaker than the noise peak at range 0; 56/56 if range bins 0 and 1 are ignored |
| C2 car in the released frames | pass: scattering gives more than half of the power in 61 % of 193 frames (84 % of the 137 frames before the car parks); the specular part adds 7.0 dB at the peak |
| C3 under 3 s per frame on the GPU | pass: median 1.14 s, worst 1.74 s (first frame) over 10 released frames with 79 to 398 points in the crop, `run_lidar` itself, Quadro P3000, load 1.1 |
| C4 code equals equations (1)-(3) with Table I within 0.5 dB | fail: scattered part off by -3.2 to +9.0 dB (wood, concrete), -4.0 to +6.0 dB (metal); humans return nothing |

**Signal.** One lidar point falls by 20.0 dB per decade of range (1/r^2 in power). A surface of constant size also loses points as 1/r^2, so its summed power follows the usual 1/r^4, as long as the lidar sampling per angle is kept. A target at 170 m folds back to 19.9 m. Doppler is right (+1 m/s gives +0.99) and folds at 3.01 m/s. `run_lidar` leaves every speed at 0, so released input never yields Doppler; the noise is drawn once per frame and sits only at zero Doppler.

**Fig. 6 (car against orientation).** Power is the sum of `loss/rho^2` over the car's points (incoherent). The paper does not define its dB scale. 90 deg is the side facing the radar at the near point of the circle.

| | specular only | scattering only | both |
|---|---|---|---|
| Peak while driving, dB (angle) | 17.6 | 11.6 (85 deg) | 18.4 (99 deg) |
| Simulated signal plus noise, peak minus floor | 5.3 dB | 1.6 dB | 4.9 dB |
| Paper, peak minus floor (read from the figure) | about 4.9 dB | about 4.9 dB | about 6.5 dB |

As in the paper, scattering is one broad hump and specular power comes in narrow peaks (none at all in 84 % of the driving frames). Our scattering peak is weaker relative to the noise. The specular part is unstable: in the last 50 frames the parked car, seen from the same pose, varies between no specular return and 18.5 dB, apparently because lidar noise tilts the estimated normals across the 2 deg limit.

**Fig. 7 (frame 0055, summed power, car / road / rest).** All metal 69.1 / 4.5 / 3.3; specular only 55.6 / 0 / 0; scattering only 13.5 / 0 / 41.6; both 69.1 / 0 / 41.6. This agrees with the paper's description: no background with specular only, no strong peak with scattering only.

**Time and memory (Table V: under 3 s, about 0.5 GB).** On the GPU `heatmap_gen` takes 0.9 s and 62 MB for 100 points, 1.3 s and 225 MB for 400, 3.0 s and 0.9 GB for 1600, 9.8 s and 3.4 GB for 6400 (GPU memory, all growing linearly). The process also needs about 1 GB of RAM. On the CPU (2 cores, load 2 to 5): 5.8 s for 100 points and 30.7 s for 400 points, 0.7 to 0.9 GB of RAM; one chirp takes 0.05 and 0.23 s. Since all speeds are 0, the 128 chirps are identical (checked: largest difference 0), so 127/128 of the chirp loop is repeated work.

**Differences between code and paper, and their effect**
- Normals are not oriented: an angle near 180 deg fails the 2 deg test. Over the 194 frames 310 near-specular points are kept and 285 lost. Orienting them raises the driving car's peak by 7.0 dB and its summed power by 4.0 dB.
- The lobe factor, L^2 in the paper, is squared again: using it once changes the car by +2.5 dB (median frame), +0.2 dB at the peak; whole scene +3.8 dB (median).
- Humans have permittivity 1 (Table I: 2) and roughness 10 mm (Table I: 0.1 mm): the Fresnel coefficient is 0, so a pedestrian is invisible. The released frames hold almost no person points, so nothing changes there.
- The code uses R where equation (2) has R^2, only the TE polarisation, and an extra factor 4 on the specular part that the paper does not mention.
- The occlusion functions are never called; the material switch `no_material` is never read; the branch for "both off" cannot run.
## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Kshitizbansal__shenron-radar-simulator.git
cd Kshitizbansal__shenron-radar-simulator
docker build -t osrr/kshitizbansal__shenron-radar-simulator:demo .
docker run --rm --init --network none osrr/kshitizbansal__shenron-radar-simulator:demo
```
For the frames, download `semantic_lidar` from the README's link and add `-v <data>/semantic_lidar:/data:ro -v <out>:/out -e SHENRON_FRAMES=/data -e SHENRON_OUT=/out` (80 s on a CPU; `<out>` must be writable by uid 1000).
## Limitations / notes
- Tables II and III need trained detectors (out of scope); Table IV and Fig. 5 need unreleased radar data. For C4, Gamma^2 is read as the TE power coefficient, as in the code, and one common offset in dB is removed.
- Frame 0019 has no car labels and is left out of the car statistics. The heading has an error of a few degrees (path and rectangle differ by 4.9 deg in the median). The released data carry no licence of their own: they are not in the image or the repository.
- Review (main session): crop, normals (own fit) and reflection model rewritten in NumPy and run on the 194 released frames: same number of points in every frame, same 595 near-specular points, scattered and oriented power equal to the table (largest difference 0.12 dB, median 0). Own signal model for 20 point targets gives the same worst errors (0.31 m, 0.19 deg). The C4 mismatch was confirmed with own formulas: a spread of about 12 dB for wood and concrete and 10 dB for metal over 0 to 80 deg. Not recomputed: heading of the car, timings.
