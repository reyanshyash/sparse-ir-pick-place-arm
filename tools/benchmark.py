"""Paired offline RGB versus RGB + wrist range benchmark."""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from functools import partial
import hashlib
import json
import platform
from pathlib import Path

from validate_controller import (
    ArmController,
    Engine,
    JOINTS,
    Message,
    Publisher,
    ROOT,
    SoftwareCamera,
    camera_observation,
    mujoco,
    np,
)
from colour_sorting_arm.simulation import EpisodeLog

IR_SIGMA_M = 0.0015
PIXEL_SIGMA_DN = 2.0
METHODS = ("camera", "camera_ir")
TARGET = [185, 125]


class Recorder(EpisodeLog):
    """Reuse the real transfer scorer without writing per-tick files."""

    def __init__(self, engine):
        self.engine = engine
        self.rows = []
        self.attempt = self.still_since = None
        self.transferred = set()
        self.log = lambda _: None

    def record(self, event, **fields):
        self.rows.append(dict(event=event, **fields))


class CameraOnly(ArmController):
    nominal_height = 0.20

    def prepare_probes(self, packet):
        self.mapper.begin(packet)
        self.steps = [("map_done", None, 0.03)]


def scene(seed):
    rng = np.random.default_rng(seed)
    heights = rng.uniform(0.185, 0.215, 2)
    engine = Engine(
        ROOT / "src/colour_sorting_arm/models/scene.xml", seed, table_heights=heights
    )
    model, data = engine.model, engine.data
    for name in ("source", "destination"):
        tabletop = model.geom(name + "_table")
        tabletop.rgba[:3] *= rng.uniform([0.95, 0.93, 0.88], [1.05, 1.00, 1.00])
    for colour in ("red", "green", "blue"):
        body = model.body(colour + "_block")
        model.geom_rgba[body.geomadr[0], :3] *= rng.uniform(0.78, 1.05, 3)
    mujoco.mj_forward(model, data)
    camera = SoftwareCamera(model)
    rgb = camera.render(data)
    # Controlled photometric model for the offline ray renderer.
    brightness = rng.uniform(0.72, 1.18)
    slope = rng.uniform(-0.18, 0.18)
    gain = brightness + slope * np.linspace(-1, 1, rgb.shape[1])
    rgb = np.clip(
        rgb * gain[None, :, None] + rng.normal(0, PIXEL_SIGMA_DN, rgb.shape), 0, 255
    ).astype(np.uint8)
    cam = camera.cam
    packet = camera_observation(
        rgb, data.cam_xpos[cam], data.cam_xmat[cam], model.cam_fovy[cam]
    )
    return engine, packet, heights.tolist()


def rollout(engine, packet, seed, colour, method, native=False, diagnostics=False):
    data, model = engine.data, engine.model
    recorder = Recorder(engine)
    rng = np.random.default_rng([seed, 99])
    replies = []
    diagnostic = {}
    command = data.ctrl.copy()

    def drive(msg):
        nonlocal command
        command = np.array(msg.data)

    def receive(msg):
        request = json.loads(msg.data)
        if "event" in request:
            recorder.handle(request["event"], request)
            return
        if request["request"] == "release":
            recorder.release()
            if diagnostics and "release" not in diagnostic:
                diagnostic["release"] = snapshot()
        result = engine.grasp(request["request"])
        recorder.grasp_check(request, result)
        replies.append(
            Message(
                data=json.dumps(dict(request_id=request["request_id"], result=result))
            )
        )

    cls = CameraOnly if method == "camera" else ArmController
    core = cls(
        model,
        Publisher(drive),
        Publisher(receive),
        Publisher(lambda _: None),
        lambda: data.time,
        lambda _: None,
    )
    core.episode = "benchmark"
    core.rgb = (
        True  # Cached overview image. Only range hits are refreshed during probing.
    )
    core.request(Message(data=f"{colour} {TARGET[0]} {TARGET[1]}"))
    joints = [model.joint(n).qposadr[0] for n in JOINTS]
    site = model.site("ir_origin").id
    sensor = model.sensor("wrist_ir").adr[0]
    next_capture = 0.0
    localization = None
    map_time = None
    block_body = model.body(colour + "_block").id

    def snapshot():
        return dict(
            tool_m=data.site("tool").xpos.tolist(),
            tool_rotation=data.site("tool").xmat.reshape(3, 3).tolist(),
            block_m=data.xpos[block_body].tolist(),
            arm_q=data.qpos[joints].tolist(),
        )

    def forward(q):
        state = mujoco.MjData(model)
        state.qpos[joints] = q
        mujoco.mj_forward(model, state)
        return state.site("tool").xpos.tolist()
    stages = []
    previous_stage = None
    # Keep the native physics timestep. Batch twenty native steps at a time
    # and use the exact first-order response for the held 10 ms setpoint.
    batch = 20
    interval = batch * model.opt.timestep
    gap = np.r_[np.full(6, 0.0026), 0.0, 0.0]
    lag = 1 - (1 - model.opt.timestep / 0.025) ** batch
    while data.time < 120:
        core.state(Message(name=JOINTS, position=data.qpos[joints]))
        for reply in replies:
            core.status(reply)
        replies.clear()
        if data.time >= next_capture:
            core.image_time = data.time
            hit = None
            if method == "camera_ir" and core.active and core.active[0] == "ir_sample":
                distance = data.sensordata[sensor]
                if distance > 0:
                    direction = data.site_xmat[site].reshape(3, 3)[:, 2]
                    hit = (
                        data.site_xpos[site]
                        + direction * (distance + rng.normal(0, IR_SIGMA_M))
                    ).tolist()
            core.observation(
                Message(
                    data=json.dumps(
                        dict(packet, stamp=data.time, episode="benchmark", ir_hit=hit)
                    )
                )
            )
            next_capture = data.time + 0.2
        core.tick()
        if diagnostics and not core.mapping and core.active and "plan" not in diagnostic:
            # Evaluation-only reads. Nothing below is fed back to the controller.
            if core.active[0] == "move" and len(core.steps) == 9:
                pick_q, drop_q = core.steps[0][1], core.steps[-3][1]
                diagnostic["plan"] = dict(
                    source_estimate_m=core.objects[colour].tolist(),
                    source_true_m=data.xpos[block_body].tolist(),
                    destination_xy_m=core.destination_xy.tolist(),
                    pick_fk_m=forward(pick_q), release_fk_m=forward(drop_q),
                    surface_map=core.mapper.serialized(),
                )
        if diagnostics and core.active and core.active[0] == "close" and "pre_close" not in diagnostic:
            diagnostic["pre_close"] = snapshot()
        if diagnostics and core.active and core.active[0] == "check_grasp" and "after_close" not in diagnostic:
            diagnostic["after_close"] = snapshot()
        stage = core.active[0] if core.active else None
        if stage != previous_stage and not core.mapping:
            stages.append(
                dict(
                    time_s=data.time,
                    stage=stage,
                    tool_m=data.site("tool").xpos.tolist(),
                    block_m=data.xpos[block_body].tolist(),
                    joint_error_rad=(core.command[:6] - core.q).tolist(),
                )
            )
        previous_stage = stage
        if not core.mapping and map_time is None:
            map_time = data.time
            estimate = core.objects.get(colour)
            if estimate is not None:
                localization = float(
                    1000 * np.linalg.norm(estimate - data.xpos[block_body])
                )
        terminal = next(
            (
                r
                for r in reversed(recorder.rows)
                if r["event"] in ("placement", "failed", "rejected", "mapping_failed")
            ),
            None,
        )
        if terminal:
            break
        if native:
            for _ in range(2 * batch):
                engine.step(command)
                recorder.sample()
            continue
        for _ in range(2):
            engine.play = np.clip(engine.play, command - gap, command + gap)
            delta = (engine.play - engine.drive) * lag
            delta[6:] = np.clip(delta[6:], -0.02 * interval, 0.02 * interval)
            engine.drive += delta
            data.ctrl[:] = engine.drive
            mujoco.mj_step(model, data, nstep=batch)
            if not core.mapping:
                mask = engine.contact_mask(colour)
                engine.contact_history[colour].extend([mask] * batch)
                recorder.sample()
    else:
        terminal = dict(event="timeout")
    checks = [r for r in recorder.rows if r["event"] == "grasp_check"]
    event = terminal["event"]
    reason = terminal.get("reason", "")
    if terminal.get("transferred"):
        outcome = "success"
    elif event == "placement":
        outcome = "placement_not_verified"
    elif event == "mapping_failed":
        outcome = (
            "ir_mapping"
            if "IR" in reason and len(packet["table_pixels"]) == 2
            else "localization"
        )
    elif event == "rejected":
        outcome = "ik" if "IK" in reason else "localization_or_target_rejected"
    elif event == "failed" and "bilateral" in reason:
        outcome = (
            "grasp_lost_after_lift"
            if checks and checks[-1]["stage"] == "after_lift"
            else "grasp_not_acquired"
        )
    else:
        outcome = "motion_or_timeout"
    return dict(
        method=method,
        outcome=outcome,
        terminal=terminal,
        grasp_checks=checks,
        localization_mm=localization,
        map_time_s=map_time,
        probe_count=core.mapper.probe_count,
        elapsed_s=data.time,
        stages=stages,
        diagnostic=diagnostic,
    )


def pair(seed, native=False):
    engine, packet, heights = scene(seed)
    colour = ("red", "green", "blue")[seed % 3]
    return dict(
        seed=seed,
        colour=colour,
        heights_m=heights,
        target_mm=TARGET,
        trials=[
            rollout(deepcopy(engine), packet, seed, colour, method, native=native)
            for method in METHODS
        ],
    )


def mean_interval(values):
    """Percentile bootstrap interval, resampling complete pairs."""
    if not len(values):
        return None
    rng = np.random.default_rng(123)
    samples = rng.choice(values, size=(10_000, len(values)), replace=True)
    return np.percentile(samples.mean(axis=1), [2.5, 97.5]).tolist()


def summarize(rows):
    metrics = {}
    for method in METHODS:
        trials = [t for row in rows for t in row["trials"] if t["method"] == method]
        counts = Counter(t["outcome"] for t in trials)
        errors = [
            t["terminal"]["distance_mm"] for t in trials if t["outcome"] == "success"
        ]
        localization = [
            t["localization_mm"] for t in trials if t["localization_mm"] is not None
        ]
        map_times = [t["map_time_s"] for t in trials if t["map_time_s"] is not None]
        flags = Counter()
        for trial in trials:
            if trial["outcome"] == "placement_not_verified":
                failed = [
                    key
                    for key in ("inside", "supported", "settled")
                    if not trial["terminal"][key]
                ]
                flags["+".join(failed)] += 1
        metrics[method] = dict(
            n=len(trials),
            success_rate=counts["success"] / len(trials),
            outcomes=dict(counts),
            failed_placement_checks=dict(flags),
            error_n=len(errors),
            verified_within_10mm=sum(e <= 10 for e in errors) / len(trials),
            mean_mm=float(np.mean(errors)) if errors else None,
            std_mm=float(np.std(errors, ddof=1)) if len(errors) > 1 else None,
            p95_mm=float(np.percentile(errors, 95)) if errors else None,
            localization_n=len(localization),
            mean_localization_mm=float(np.mean(localization)) if localization else None,
            mean_mapping_time_s=float(np.mean(map_times)) if map_times else None,
        )
    paired = Counter(
        tuple(t["outcome"] == "success" for t in row["trials"]) for row in rows
    )
    jointly_successful = [
        [t["terminal"]["distance_mm"] for t in row["trials"]]
        for row in rows
        if all(t["outcome"] == "success" for t in row["trials"])
    ]
    labels = {
        (True, True): "both",
        (True, False): "camera_only",
        (False, True): "ir_only",
        (False, False): "neither",
    }
    delta = np.diff(jointly_successful, axis=1).ravel() if jointly_successful else []
    return dict(
        methods=metrics,
        paired_success={label: paired[key] for key, label in labels.items()},
        paired_success_difference_pp=100
        * (paired[False, True] - paired[True, False])
        / len(rows),
        paired_success_difference_95_ci_pp=mean_interval(
            [
                100 * (int(result[1]) - int(result[0]))
                for result, count in paired.items()
                for _ in range(count)
            ]
        ),
        joint_success_n=len(delta),
        joint_success_error_difference_95_ci_mm=mean_interval(delta),
        joint_success_mean_ir_minus_camera_mm=float(np.mean(delta))
        if len(delta)
        else None,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=512)
    parser.add_argument("--seed", type=int, default=23000)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument(
        "--native", action="store_true",
        help="Update actuation and contact history at every native physics step",
    )
    parser.add_argument("--output", type=Path, default=ROOT / "results" / "ablation")
    parser.add_argument(
        "--summary-only",
        action="store_true",
        help="Recompute the summary from the output directory's existing trials",
    )
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    trials_path = args.output / "trials.jsonl"
    if args.summary_only:
        rows = [json.loads(line) for line in trials_path.read_text().splitlines()]
    else:
        rows = []
        sources = [
            Path(__file__), ROOT / "tools/validate_controller.py",
            *sorted((ROOT / "src/colour_sorting_arm/colour_sorting_arm").glob("*.py")),
            ROOT / "src/colour_sorting_arm/models/scene.xml",
        ]
        manifest = dict(
            seed=args.seed, trials=args.trials, native=args.native,
            python=platform.python_version(), mujoco=mujoco.__version__,
            ir_sigma_m=IR_SIGMA_M, pixel_sigma_dn=PIXEL_SIGMA_DN,
            source_sha256={
                str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                for p in sources
            },
        )
        if trials_path.exists():
            raise FileExistsError(
                "Use a fresh output directory; existing trials will not be overwritten"
            )
        (args.output / "manifest.json").write_text(
            json.dumps(manifest, indent=2) + "\n"
        )
        for p in sources:
            snapshot = args.output / "source" / p.relative_to(ROOT)
            snapshot.parent.mkdir(parents=True, exist_ok=True)
            snapshot.write_bytes(p.read_bytes())
        with ProcessPoolExecutor(args.workers) as pool, trials_path.open("x") as out:
            for row in pool.map(
                partial(pair, native=args.native),
                range(args.seed, args.seed + args.trials),
            ):
                rows.append(row)
                out.write(json.dumps(row, allow_nan=False) + "\n")
                out.flush()
                if len(rows) % 64 == 0:
                    print(f"{len(rows)}/{args.trials} scene pairs complete", flush=True)
    summary = summarize(rows)
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
