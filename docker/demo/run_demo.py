"""SHENRON demo: point targets, reflection model and a synthetic street scene (CPU, offline)."""
import contextlib
import copy
import csv
import io
import os
import tempfile
import time

import matplotlib
import numpy as np

import reflection
import shenron_env

matplotlib.use("Agg")
FAILED = []


def quiet(function, *args):
    with contextlib.redirect_stdout(io.StringIO()):
        return function(*args)


def check(name, good, text, counts=True):
    print(f"  [{'PASS' if good else 'FAIL'}] {name}: {text}")
    if counts and not good:
        FAILED.append(name)


def simulate(env, radar, points, speed=0.0, loss=1.0):
    """points: list of (range, azimuth in degrees, + to the right) -> authors' ADC cube."""
    points = np.atleast_2d(np.array(points, dtype=float))
    theta = np.pi / 2 - np.deg2rad(points[:, 1])
    ones = np.ones(len(points))
    return quiet(env.heatmap.heatmap_gen, points[:, 0], theta, loss * ones, speed * ones, radar, 1, 0)


def locate(cube, radar, angle_size=4096, first_bin=0):
    """Range (m) and azimuth (deg) of the strongest cell of chirp 0, from a given range bin on."""
    ranges = np.fft.fft(cube[0], axis=1)
    ranges[:, :first_bin] = 0
    fft = np.fft.fftshift(np.fft.fft(ranges, angle_size, axis=0), axes=0)
    row, column = np.unravel_index(np.argmax(np.abs(fft)), fft.shape)
    sine = 2 * (row - angle_size / 2) / angle_size
    return column * radar.range_res, float(np.rad2deg(np.arcsin(np.clip(sine, -1, 1)))), np.abs(fft).max()


def point_targets(env, out):
    print("\n1. Point targets through the authors' heatmap_gen (ti_cascade)")
    rows, amplitude = [], {}
    for noise in (False, True):
        radar = shenron_env.make_radar(env, chirps=1, noise=noise)
        np.random.seed(0)
        for distance in (3, 5, 10, 20, 40, 80, 120, 145):
            for azimuth in (-60, -30, -10, 0, 10, 30, 60):
                # the loss used is that of a metal point in frontal incidence
                loss = sum(reflection.code(np.array([0.0]), np.array([4])))[0]
                cube = simulate(env, radar, [(distance, azimuth)], loss=loss)
                found = locate(cube, radar)
                rows.append([int(noise), distance, azimuth, *found, *locate(cube, radar, first_bin=2)[:2]])
                if azimuth == 0 and not noise:
                    amplitude[distance] = np.sqrt(np.mean(np.abs(cube) ** 2))
    with open(os.path.join(out, "point_targets.csv"), "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["noise", "range_m", "azimuth_deg", "found_range_m", "found_azimuth_deg", "peak",
                         "found_range_without_bins_0_1", "found_azimuth_without_bins_0_1"])
        writer.writerows(rows)
    table = np.array(rows, dtype=float)
    for noise, column, title in ((0, 3, "C1 without noise"), (1, 3, "with the recorded noise, strongest cell"),
                                 (1, 6, "with the recorded noise, range bins 0 and 1 ignored")):
        part = table[table[:, 0] == noise]
        d_range, d_angle = np.abs(part[:, column] - part[:, 1]), np.abs(part[:, column + 1] - part[:, 2])
        good = (d_range <= 0.586) & (d_angle <= 1)
        check(title, good.all(), f"{good.sum()}/{len(part)} targets; worst error {d_range.max():.2f} m, {d_angle.max():.2f} deg", counts=column == 3 and not noise)
        if not good.all():
            print(f"      missed: ranges {sorted(set(part[~good][:, 1]))} m, weaker than the noise at range 0")
    distances = np.array(sorted(amplitude))
    slope = np.polyfit(np.log10(distances), 20 * np.log10([amplitude[d] for d in distances]), 1)[0]
    check("range law of one lidar point", abs(slope + 20) < 1, f"{slope:.1f} dB per decade (1/r^2)")
    radar = shenron_env.make_radar(env, chirps=1, noise=False)
    found = locate(simulate(env, radar, [(170, 0)]), radar)[0]
    check("170 m target folds back", abs(found - (170 - radar.max_range)) < 0.6, f"seen at {found:.1f} m")
    radar = shenron_env.make_radar(env, noise=False)
    radar.nRx = 2
    radar.get_noise = lambda: np.zeros((2, 256), dtype=complex)
    limit = radar.c / radar.f / 4 / radar.chirp_rep
    for speed in (1.0, -2.0, 5.0):
        cube = simulate(env, radar, [(20, 0)], speed=speed)
        spectrum = np.abs(np.fft.fft(np.fft.fft(cube[:, 0], axis=1)[:, 34]))
        found = np.fft.fftfreq(128)[spectrum.argmax()] * 2 * limit
        folded = (speed + limit) % (2 * limit) - limit
        check(f"Doppler {speed:+.0f} m/s", abs(found - folded) < 0.05,
              f"{found:+.2f} m/s (unambiguous +-{limit:.2f} m/s, expected {folded:+.2f})")


def reflection_model(env, out):
    print("\n2. Reflection model: get_loss against equations (1)-(3) with Table I")
    angle = np.deg2rad(np.arange(0, 81.0, 0.5))
    radar = shenron_env.make_radar(env)
    curves, diff = {"angle_deg": np.rad2deg(angle)}, {}
    for material, name in reflection.NAMES.items():
        points = np.zeros((len(angle), 5))
        points[:, 4] = material
        ones = np.ones(len(angle))
        _, scattered, specular = env.sceneset.get_loss(points, 10 * ones, np.pi / 2 * ones, angle, radar, env.config)
        mine = reflection.code(angle, np.full(len(angle), material))
        if not np.allclose(mine[0] + mine[1], specular + scattered, rtol=1e-9):
            FAILED.append("own copy of get_loss")
        paper_spec, paper_scat = reflection.paper(angle, material)
        curves.update({f"{name}_code_spec": specular, f"{name}_code_scat": scattered,
                       f"{name}_paper_spec": paper_spec, f"{name}_paper_scat": paper_scat})
        with np.errstate(divide="ignore"):
            diff[name] = 10 * np.log10(scattered / paper_scat)
        print(f"  {name:9s} at 0/30/60 deg, scattered: code {scattered[[0, 60, 120]].round(3)}  "
              f"specular at 0 deg: {specular[0]:.1f}")
    header = ",".join(curves)
    np.savetxt(os.path.join(out, "reflection_curves.csv"), np.array(list(curves.values())).T,
               delimiter=",", header=header, comments="")
    offset = np.median(np.concatenate([d[np.isfinite(d)] for d in diff.values()]))
    for name, values in diff.items():
        shifted = values - offset
        text = "returns nothing (permittivity 1)" if not np.isfinite(values).all() else \
            f"scattered part differs by {shifted.min():+.1f} to {shifted.max():+.1f} dB over 0-80 deg"
        check(f"C4 {name}", np.isfinite(values).all() and np.abs(shifted).max() < 0.5, text, counts=False)
    print("  (C4 describes the released code; it does not count for the result of the demo)")


def box_hits(directions, centre, size, yaw):
    """Distance along each ray from the origin to a vertical box (inf = no hit)."""
    cosine, sine = np.cos(yaw), np.sin(yaw)
    turn = np.array([[cosine, sine, 0], [-sine, cosine, 0], [0, 0, 1]])
    origin, rays = turn @ -np.array(centre), directions @ turn.T
    with np.errstate(divide="ignore", invalid="ignore"):
        near = (-np.array(size) / 2 - origin) / rays
        far = (np.array(size) / 2 - origin) / rays
    enter, leave = np.minimum(near, far).max(1), np.maximum(near, far).min(1)
    return np.where((enter < leave) & (enter > 0), enter, np.inf)


def synthetic_scene(yaw_deg=3.0):
    """64-channel lidar view of a car, a pedestrian, a wall and the road, in the authors' file format."""
    az, el = np.meshgrid(np.deg2rad(np.arange(-50, 50, 0.35)), np.deg2rad(np.linspace(-22.5, 22.5, 64)))
    rays = np.stack([np.cos(el) * np.sin(az), np.cos(el) * np.cos(az), np.sin(el)], -1).reshape(-1, 3)
    objects = [(13, (-2.5, 13, -0.35), (4.6, 1.8, 1.4), np.deg2rad(yaw_deg)),
               (11, (3.5, 9, -0.2), (0.5, 0.4, 1.7), 0.0), (2, (0, 24.0, 1.0), (40, 0.4, 4.0), 0.0)]
    hits = np.array([box_hits(rays, *item[1:]) for item in objects])
    with np.errstate(divide="ignore"):
        road = np.where(rays[:, 2] < 0, -1.06 / rays[:, 2], np.inf)
    hits = np.vstack([hits, road])
    label = np.array([item[0] for item in objects] + [0])[hits.argmin(0)]
    distance = hits.min(0)
    keep = distance < 60
    xyz = rays[keep] * distance[keep, None] + np.random.default_rng(1).normal(0, 0.01, (keep.sum(), 3))
    return np.column_stack([xyz[:, 0], xyz[:, 2], xyz[:, 1], label[keep]])


def to_points(env, frame):
    """The lines of run_lidar between np.load and Cropped_forRadar; column 3 carries the point index."""
    mapped = env.utils.new_map_material(frame.copy())
    points = np.zeros((len(mapped), 6))
    points[:, [0, 1, 2]] = mapped[:, [0, 2, 1]]
    points[:, 5] = mapped[:, 3]
    points[:, 3] = np.arange(len(mapped))
    return points


def crop(env, points, radar, **flags):
    """Authors' Cropped_forRadar; returns rho, theta, loss, index in the frame, angles."""
    config = copy.deepcopy(env.config)
    config.update(flags)
    rho, theta, loss, index, angles = quiet(env.lidar.Cropped_forRadar, points, np.zeros(3), 0, radar, config)
    return rho, theta, loss, index.astype(int), angles


def range_angle(cube):
    return np.abs(np.fft.fftshift(np.fft.fft(np.fft.fft(cube[0], axis=1), 256, axis=0), axes=0))


def scene(env, out):
    print("\n3. Synthetic scene through Cropped_forRadar and heatmap_gen")
    frame = synthetic_scene()
    radar = shenron_env.make_radar(env, chirps=1)
    np.random.seed(0)
    points = to_points(env, frame)
    rho, theta, loss, index, angles = crop(env, points, radar)
    label = frame[index, 3]
    material = points[index, 5].astype(int)
    power = loss / rho ** 2
    for value, name in ((13, "car"), (11, "pedestrian"), (2, "wall")):
        mask = label == value
        print(f"  {name:10s} {mask.sum():4d} points, {100 * power[mask].sum() / power.sum():6.2f} % of the power")
    lost = (angles > np.deg2rad(178)).sum()
    print(f"  points within 2 deg of the normal: {(angles < np.deg2rad(2)).sum()} kept as specular, "
          f"{lost} lost because the normal points away")
    fixed = sum(reflection.code(angles, material, oriented=True, human_eps=2, human_sigma=1e-4))
    for value, name in ((13, "car"), (11, "pedestrian")):
        mask = label == value
        print(f"  {name}: power {power[mask].sum():.4f} as released, {(fixed[mask] / rho[mask] ** 2).sum():.4f} "
              "with normals towards the radar and the human values of Table I")
    cube = quiet(env.heatmap.heatmap_gen, rho, theta, loss, np.zeros(len(rho)), radar, 1, 0)
    image = range_angle(cube)
    row, column = np.unravel_index(image.argmax(), image.shape)
    sine, distance = (row - 128) / 128, column * radar.range_res
    x, y = distance * sine, distance * np.sqrt(1 - sine ** 2)
    inside = abs(x + 2.5) < 2.9 and 11.4 < y < 14.6
    check("strongest radar cell lies on the car", inside, f"x {x:.1f} m, y {y:.1f} m (car centre -2.5, 13)")
    np.savez_compressed(os.path.join(out, "scene.npz"), frame=frame, range_angle=image.astype(np.float32))
    draw(frame, image, radar, os.path.join(out, "scene.png"))


def draw(frame, image, radar, path):
    import matplotlib.pyplot as plt
    figure, axes = plt.subplots(1, 2, figsize=(10, 4.6), sharex=True, sharey=True)
    for value, name, colour in ((0, "road (ignored)", "#d0d0d0"), (2, "wall", "#4a7ab5"),
                                (13, "car", "#d1603d"), (11, "pedestrian", "#3a9a5b")):
        mask = frame[:, 3] == value
        axes[0].scatter(frame[mask, 0], frame[mask, 2], s=2, color=colour, label=name)
    axes[0].legend(loc="lower left", markerscale=4, fontsize=8)
    axes[0].set(title="Lidar points by class", xlabel="x (m)", ylabel="y (m)")
    sine, distance = np.meshgrid((np.arange(256) - 128) / 128, np.arange(256) * radar.range_res, indexing="ij")
    level = 20 * np.log10(image / image.max())
    mesh = axes[1].pcolormesh(distance * sine, distance * np.sqrt(1 - sine ** 2), level, vmin=-50, vmax=0,
                              shading="gouraud", cmap="viridis")
    figure.colorbar(mesh, ax=axes[1], label="dB below the peak")
    axes[1].set(title="Simulated radar, chirp 0", xlabel="x (m)", xlim=(-12, 12), ylim=(0, 30))
    figure.tight_layout()
    figure.savefig(path, dpi=110)


def main():
    start = time.time()
    out = os.environ.get("SHENRON_OUT") or tempfile.mkdtemp(prefix="shenron_")
    env = shenron_env.load(force_cpu="SHENRON_GPU" not in os.environ)
    print(f"[demo] device: {'GPU' if env.gpu else 'CPU'}; output in {out}")
    point_targets(env, out)
    reflection_model(env, out)
    scene(env, out)
    if os.environ.get("SHENRON_FRAMES"):
        import analyze_frames
        analyze_frames.run(env, os.environ["SHENRON_FRAMES"], out)
    print(f"\n[demo] {time.time() - start:.0f} s; failed checks: {', '.join(FAILED) or 'none'}")
    print(f"[demo] RESULT: {'FAIL' if FAILED else 'PASS'}")
    return bool(FAILED)


if __name__ == "__main__":
    raise SystemExit(main())
