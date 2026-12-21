"""Headless paired scenarios. Virtual ticks pause during solver measurements."""
import argparse
import csv
import json
import os
import sys
from pathlib import Path

os.environ['OPENBLAS_NUM_THREADS'] = '1'
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'rrt_core'))
import numpy as np
from online_sim import Simulation, SCENARIOS, DT, LEAD_TICKS
from local_repair import peak_curvature


def run(sim, case):
    sim.case = case
    sim.reset()
    gap = float('inf')
    for _ in range(1500):
        sim.advance()
        if sim.pending is not None:
            sim.pending.result()
        for box in sim.frame(sim.tick).values():
            delta = abs(sim.trace[-1]-box[0])-np.asarray(box[1])/2-sim.half
            gap = min(gap, delta.max())
        if sim.phase in ('GOAL', 'CONFLICT') or (case == 'blocked' and sim.phase == 'HOLD'):
            break
    costs = np.asarray(sim.costs)*1000
    points = np.asarray(sim.trace)
    steps = np.diff(points, axis=0)
    return dict(seed=sim.seed, obstacle_seed=sim.obstacle_seed,
                obstacle_count=len(sim.visible) if sim.random_world else None, case=case, phase=sim.phase, seconds=round(sim.tick*DT, 2),
                length_m=round(np.linalg.norm(steps, axis=1).sum(), 4),
                peak_curvature_per_m=round(peak_curvature(points), 4),
                xy_backtrack_m=round(np.maximum(-steps[:, :2], 0).sum(), 4),
                trigger_windows_s=json.dumps([round(h['window_s'], 3) for h in sim.handovers]),
                sampled_clearance_violation=bool(gap <= 0.),
                sampled_box_margin_m=round(gap, 5) if np.isfinite(gap) else '',
                switches=sim.switches, brakes=sim.brakes, escapes=sim.escapes,
                backup_switches=sum(h['backup_index'] > 0 for h in sim.handovers),
                local=sum(h.get('keeps_suffix', False) for h in sim.handovers),
                retimed=sum(h.get('delay_s', 0.) > 0. for h in sim.handovers),
                max_pva_error=max((max(h['pva_errors']+h.get('rejoin_errors', []))
                                   for h in sim.handovers), default=0.),
                over_budget=int(sum(costs > LEAD_TICKS*DT*1000)),
                solve_ms=json.dumps(costs.round(2).tolist()), error=sim.error)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, default=Path.home()/'rrt_maps/site.json')
    parser.add_argument('--runs', type=int, default=30)
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--obstacle-seed', type=int, default=42)
    parser.add_argument('--obstacle-count', type=int, choices=range(1,6), default=3)
    parser.add_argument('--cases', choices=SCENARIOS, nargs='+', default=SCENARIOS)
    args = parser.parse_args()
    data = json.loads(args.map.read_text())
    writer = None
    for seed in range(args.seed, args.seed+args.runs):
        sim = Simulation(data, args.cases[0], seed, args.obstacle_seed, args.obstacle_count)
        with sim.pool:
            for case in args.cases:
                row = run(sim, case)
                if writer is None:
                    writer = csv.DictWriter(sys.stdout, fieldnames=row)
                    writer.writeheader()
                writer.writerow(row)
                sys.stdout.flush()
