"""Replay the frozen IR benchmark and account for every final XY error vector.

All ground-truth reads are evaluation only. Signed projections add to the final
error magnitude; component magnitudes do not. This is an accounting identity,
not an intervention claiming that removing one cause leaves others unchanged.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
from pathlib import Path
import shutil

from benchmark import ROOT, TARGET, np, rollout, scene


def components(trial, true_target_m):
    d = trial['diagnostic']
    p = d['plan']
    pre, close, release = [d[k] for k in ('pre_close', 'after_close', 'release')]
    r0, rc, rr = [np.asarray(s['tool_rotation']) for s in (pre, close, release)]
    source, estimate, pick_fk = [np.asarray(p[k]) for k in ('source_true_m', 'source_estimate_m', 'pick_fk_m')]
    t0, b0 = np.asarray(pre['tool_m']), np.asarray(pre['block_m'])
    gr0 = r0.T @ (b0 - t0)
    grc = rc.T @ (np.asarray(close['block_m']) - close['tool_m'])
    grr = rr.T @ (np.asarray(release['block_m']) - release['tool_m'])
    carry = rr @ r0.T
    reference = np.array([0., 0., .008])
    local = lambda v: 1000 * np.asarray(v)[:2] * [1, -1]
    destination = np.asarray(p['destination_xy_m'])
    release_fk = np.asarray(p['release_fk_m'])
    tr = np.asarray(release['tool_m'])
    br = np.asarray(release['block_m'])
    delta = np.asarray(trial['terminal']['delta_mm'])
    fine = dict(
        destination_perception=local(destination - true_target_m[:2]),
        source_perception=local(carry @ (source - estimate)),
        pickup_ik=local(-carry @ (pick_fk - (estimate + reference))),
        pickup_tracking=local(-carry @ (t0 - pick_fk)),
        grasp_reference_rotation=local(-carry @ reference),
        pregrasp_block_motion=local(carry @ (b0 - source)),
        closure_motion=local(rr @ (grc - gr0)),
        transport_motion=local(rr @ (grr - grc)),
        release_ik=local(release_fk[:2] - destination),
        release_tracking=local(tr - release_fk),
        opening_and_settling=delta - local(br[:2] - true_target_m[:2]),
    )
    residual = delta - sum(fine.values())
    if np.linalg.norm(residual) > 1e-8:
        raise AssertionError(f'Accounting does not close: {residual}')
    grouped = dict(
        perception=fine['destination_perception'] + fine['source_perception'],
        ik=fine['pickup_ik'] + fine['release_ik'],
        physical_tracking=fine['pickup_tracking'] + fine['release_tracking'],
        closure_motion=fine['closure_motion'],
        transport_motion=fine['transport_motion'],
        opening_and_settling=fine['opening_and_settling'],
        reference_and_pregrasp=fine['grasp_reference_rotation'] + fine['pregrasp_block_motion'],
    )
    return dict(
        fine_mm={k:v.tolist() for k,v in fine.items()},
        grouped_mm={k:v.tolist() for k,v in grouped.items()},
        final_delta_mm=delta.tolist(), residual_mm=residual.tolist(),
        source_localization_xyz_mm=(1000 * (estimate-source)).tolist(),
        gripper_relative_close_mm=(1000*grc).tolist(),
        gripper_relative_release_mm=(1000*grr).tolist(),
    )


def run(seed):
    engine, packet, heights = scene(seed)
    colour = ('red', 'green', 'blue')[seed % 3]
    table = engine.model.geom('destination_table')
    target = table.pos.copy()
    target[:2] += table.size[:2]*[-1,1] + np.asarray(TARGET)*[1,-1]/1000
    result = rollout(engine, packet, seed, colour, 'camera_ir', diagnostics=True)
    if result['outcome'] != 'success':
        raise AssertionError(f'Replay changed outcome: {seed}, {result["outcome"]}')
    return dict(seed=seed, colour=colour, heights_m=heights, trial=result,
                accounting=components(result, target))


def summarize(rows):
    result = {}
    errors = np.array([r['trial']['terminal']['distance_mm'] for r in rows])
    for label, chosen in [('all',np.ones(len(rows),bool)),('within_10mm', errors <= 10),('over_10mm', errors > 10)]:
        selected = [r for r,keep in zip(rows,chosen) if keep]
        if not selected:
            continue
        delta = np.array([r['accounting']['final_delta_mm'] for r in selected])
        lengths = np.linalg.norm(delta,axis=1)
        directions = delta/np.maximum(lengths[:,None],1e-12)
        entry = dict(n=len(selected),mean_error_mm=float(lengths.mean()),components={},fine={})
        for key,output in [('grouped_mm','components'),('fine_mm','fine')]:
            for name in selected[0]['accounting'][key]:
                vectors = np.array([r['accounting'][key][name] for r in selected])
                projected = np.sum(vectors*directions,axis=1)
                entry[output][name] = dict(
                    mean_signed_projection_mm=float(projected.mean()),
                    mean_magnitude_mm=float(np.linalg.norm(vectors,axis=1).mean()),
                    mean_xy_mm=vectors.mean(axis=0).tolist(),
                    std_projection_mm=float(projected.std(ddof=1)) if len(projected)>1 else None,
                )
        assert abs(sum(v['mean_signed_projection_mm'] for v in entry['components'].values())-entry['mean_error_mm'])<1e-8
        result[label]=entry
    result['max_closure_residual_mm']=max(np.linalg.norm(r['accounting']['residual_mm']) for r in rows)
    result['n']=len(rows)
    return result


def split_perception(row, camera_origin):
    """Same observed rays, but intersected with true horizontal table planes.

    This evaluation-only reprojection isolates plane-fit effects from image
    outline/centroid effects. It is not a new physical rollout or a deployable
    estimator: the true heights are deliberately oracle information here.
    """
    from colour_sorting_arm.perception import table_frame
    d = row['trial']['diagnostic']
    p = d['plan']
    camera = np.asarray(camera_origin)
    source_z, destination_z = row['heights_m']

    def reproject(points, height):
        points = np.asarray(points)
        return camera + (points-camera) * ((height-camera[2])/(points[...,2]-camera[2]))[...,None]

    surface = p['surface_map']
    dest = surface['tables'][surface['roles'].index('destination')]
    oracle_polygon = reproject(dest['polygon'], destination_z)
    origin, axes = table_frame(oracle_polygon)
    oracle_destination = origin + np.asarray(TARGET)/1000 @ axes
    estimate = np.asarray(p['source_estimate_m'])
    oracle_source = reproject(estimate+[0,0,.025], source_z+.05)-[0,0,.025]
    rotation = np.asarray(d['release']['tool_rotation']) @ np.asarray(d['pre_close']['tool_rotation']).T
    local = lambda v: 1000*np.asarray(v)[:2]*[1,-1]
    fine = row['accounting']['fine_mm']
    destination_range = local(np.asarray(p['destination_xy_m'])-oracle_destination)
    source_range = local(rotation @ (oracle_source-estimate))
    return dict(
        destination_image=np.asarray(fine['destination_perception'])-destination_range,
        destination_range=destination_range,
        source_image=np.asarray(fine['source_perception'])-source_range,
        source_range=source_range,
    )


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed',type=int,default=23000)
    parser.add_argument('--trials',type=int,default=512)
    parser.add_argument('--workers',type=int,default=8)
    parser.add_argument('--output',type=Path,default=ROOT/'results/error_decomposition_512')
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    sources=[Path(__file__),ROOT/'tools/benchmark.py',ROOT/'tools/validate_controller.py',*sorted((ROOT/'src/colour_sorting_arm/colour_sorting_arm').glob('*.py')),ROOT/'src/colour_sorting_arm/models/scene.xml']
    original={r['seed']:r['trials'][1] for r in map(json.loads,(ROOT/'results/ablation_improved_512/trials.jsonl').read_text().splitlines())}
    rows=[]
    with (args.output/'trials.jsonl').open('x') as stream:
        for source in sources:
            target=args.output/'source'/source.relative_to(ROOT)
            target.parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(source,target)
        (args.output/'manifest.json').write_text(json.dumps(dict(seed=args.seed,trials=args.trials,source_sha256={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}),indent=2)+'\n')
        with ProcessPoolExecutor(args.workers) as pool:
            for row in pool.map(run,range(args.seed,args.seed+args.trials)):
                old=original[row['seed']]
                np.testing.assert_allclose(row['trial']['terminal']['delta_mm'],old['terminal']['delta_mm'],rtol=0,atol=1e-9)
                rows.append(row)
                stream.write(json.dumps(row,allow_nan=False)+'\n');stream.flush()
                if len(rows)%64==0: print(f'{len(rows)}/{args.trials} exact-matching replays complete',flush=True)
    summary=summarize(rows)
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    main()
