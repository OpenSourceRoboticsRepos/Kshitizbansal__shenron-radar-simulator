"""Released lidar frames (scene 1, a car driving in a circle): Fig. 6 and Fig. 7 of the article."""
import csv
import os

import numpy as np

import reflection
import run_demo
import shenron_env

MODELS = {"both": {}, "spec": {"USE_DIFF": False}, "scat": {"USE_SPEC": False}}
VEHICLE = (13, 14, 15, 16)


def decibel(value):
    return 10 * np.log10(np.maximum(value, 1e-30))


def track(frames):
    """Median position (x, depth) of the moving car in every frame."""
    centre, path = None, []
    for frame in frames:
        car = frame[frame[:, 3] == 13][:, [0, 2]]
        if centre is None:
            centre = np.median(car, axis=0)
        for _ in range(4):
            near = car[np.linalg.norm(car - centre, axis=1) < 3.2]
            if len(near) >= 5:
                centre = np.median(near, axis=0)
        path.append(centre)
    return np.array(path)


def heading_from_path(path, half=6):
    """Direction of travel (deg) and speed (m/frame) from a local quadratic fit of the path."""
    result, pace = np.zeros(len(path)), np.zeros(len(path))
    for i in range(len(path)):
        window = np.arange(max(0, i - half), min(len(path), i + half + 1))
        speed = [np.polyfit(window - i, path[window, axis], 2)[1] for axis in (0, 1)]
        result[i], pace[i] = np.rad2deg(np.arctan2(speed[1], speed[0])), np.hypot(*speed)
    return result, pace


def combine(travel, pace, box, moving=0.1):
    """Box direction, with its quarter turn chosen by the path while driving and by continuity when parked."""
    result, last = np.zeros(len(travel)), travel[0]
    for i in range(len(travel)):
        guess = travel[i] if pace[i] > moving else last
        if np.isfinite(box[i]):
            last = box[i] + 90 * np.round((guess - box[i]) / 90)
        else:
            last = guess
        result[i] = last
    return result


def heading_from_box(points):
    """Direction (deg, modulo 90) of the L shape: rectangle whose sides are closest to the points."""
    best, answer = np.inf, 0.0
    for degrees in range(90):
        angle = np.deg2rad(degrees)
        first = points @ np.array([np.cos(angle), np.sin(angle)])
        second = points @ np.array([-np.sin(angle), np.cos(angle)])
        gap = np.minimum(np.minimum(first - first.min(), first.max() - first),
                         np.minimum(second - second.min(), second.max() - second))
        cost = np.minimum(gap, 0.3).sum()
        if cost < best:
            best, answer = cost, float(degrees)
    return answer


def adc(env, radar, rho, theta, loss, batch=600):
    """Authors' heatmap_gen without noise, in batches of points (the signal is a sum over points)."""
    total = np.zeros((radar.chirps, radar.nRx, radar.N_sample), dtype=complex)
    for i in range(0, len(rho), batch):
        part = slice(i, i + batch)
        total += run_demo.quiet(env.heatmap.heatmap_gen, rho[part], theta[part], loss[part],
                                np.zeros(len(rho[part])), radar, 1, 0)
    return total


def run(env, folder, out):
    names = sorted(name for name in os.listdir(folder) if name.endswith(".npy"))
    frames = [np.load(os.path.join(folder, name), allow_pickle=False) for name in names]
    path = track(frames)
    travel, pace = heading_from_path(path)
    boxes = []
    for frame, centre in zip(frames, path):
        near = np.isin(frame[:, 3], VEHICLE) & (np.linalg.norm(frame[:, [0, 2]] - centre, axis=1) < 3.5)
        boxes.append(heading_from_box(frame[near][:, [0, 2]]) if near.sum() > 10 else np.nan)
    heading = combine(travel, pace, np.array(boxes))
    sight = np.rad2deg(np.arctan2(path[:, 1], path[:, 0]))
    # 90 deg: the side of the car faces the radar while it drives to the right
    aspect = (sight - heading + 100) % 360 - 100
    radar = shenron_env.make_radar(env, chirps=1, noise=False)
    noisy = shenron_env.make_radar(env, chirps=1)
    np.random.seed(0)
    rows, maps = [], {}
    for i, (name, frame) in enumerate(zip(names, frames)):
        points = run_demo.to_points(env, frame)
        rho, theta, loss, index, angles = run_demo.crop(env, points, radar)
        losses = {"both": loss}
        for model in ("spec", "scat"):
            losses[model] = run_demo.crop(env, points, radar, **MODELS[model])[2]
        position = frame[index][:, [0, 2]]
        car = np.isin(frame[index, 3], VEHICLE) & (np.linalg.norm(position - path[i], axis=1) < 3.5)
        material = points[index, 5].astype(int)
        elevation = np.arccos(points[index, 2] / rho)
        row = {"frame": name[:4], "points_file": len(frame), "points_crop": len(rho), "points_car": int(car.sum()),
               "car_x": path[i, 0], "car_y": path[i, 1], "heading": heading[i], "aspect": aspect[i],
               "travel": travel[i], "speed_m_s": 10 * pace[i], "box_heading_mod90": boxes[i],
               "spec_kept_all": int((angles < np.deg2rad(2)).sum()), "spec_lost_all": int((angles > np.deg2rad(178)).sum()),
               "spec_kept_car": int((angles[car] < np.deg2rad(2)).sum()),
               "spec_lost_car": int((angles[car] > np.deg2rad(178)).sum())}
        noise = noisy.get_noise()
        row["noise_adc_power"] = float((np.abs(noise) ** 2).sum())
        for model, values in losses.items():
            row[f"car_{model}"] = (values[car] / rho[car] ** 2).sum()
            row[f"scene_{model}"] = (values / rho ** 2).sum()
            cube = adc(env, radar, rho[car], theta[car], values[car])
            row[f"car_adc_{model}"] = float((np.abs(cube) ** 2).sum())
            row[f"car_adc_noise_{model}"] = float((np.abs(cube[0] + noise) ** 2).sum())
        variants = {"as_code": {}, "oriented": {"oriented": True}, "human_eps2": {"human_eps": 2},
                    "lobe_once": {"lobe_power": 1},
                    "all_three": {"oriented": True, "human_eps": 2, "lobe_power": 1}}
        for variant, flags in variants.items():
            power = sum(reflection.code(angles, material, elevation, **flags)) / rho ** 2
            row[f"car_{variant}"], row[f"scene_{variant}"] = power[car].sum(), power.sum()
        rows.append(row)
        if i % 40 == 0:
            maps[name[:4]] = run_demo.range_angle(adc(env, radar, rho, theta, loss) + noise).astype(np.float32)
    with open(os.path.join(out, "frames.csv"), "w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    best = int(np.argmax([row["car_both"] * (row["speed_m_s"] > 1) for row in rows]))
    ablation(env, frames[best], names[best], path[best], radar, noisy, out, maps)
    np.savez_compressed(os.path.join(out, "range_angle_maps.npz"), **maps)
    print(f"\n4. {len(rows)} released frames analysed; strongest return of the moving car in frame {names[best]}")


def ablation(env, frame, name, centre, radar, noisy, out, maps):
    """Fig. 7: everything metal (road included), specular only, scattering only, both."""
    noise = noisy.get_noise()
    table = []
    for model in ("no_material", "spec", "scat", "both"):
        points = run_demo.to_points(env, frame)
        if model == "no_material":
            points[frame[:, 3] != 255, 5] = 4
        rho, theta, loss, index, _ = run_demo.crop(env, points, radar, **MODELS.get(model, {}))
        position = frame[index][:, [0, 2]]
        car = np.isin(frame[index, 3], VEHICLE) & (np.linalg.norm(position - centre, axis=1) < 3.5)
        road = frame[index, 3] == 0
        power = loss / rho ** 2
        table.append([name, model, len(rho), int(car.sum()), int(road.sum()), power[car].sum(), power[road].sum(),
                      power[~car & ~road].sum()])
        maps[f"ablation_{model}"] = run_demo.range_angle(adc(env, radar, rho, theta, loss) + noise).astype(np.float32)
    with open(os.path.join(out, "ablation.csv"), "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["frame", "model", "points", "points_car", "points_road", "power_car", "power_road", "power_rest"])
        writer.writerows(table)
