"""Truth is consumed only after each planner step, never by the forecast solver."""
import csv
import json

import numpy as np
from online_sim import Simulation
from predictive_world import DT, CASES, observations, Pendulum
from predictive_rrt import Experiment, HALF, sphere_gap, tether_box
from preview_3d import VoxelScene, plan_trajectory


def write_csv(path, fields, rows):
    with path.open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(fields.split())
        writer.writerows(rows)


class Log:
    def __init__(self):
        self.rows, self.truth, self.forecasts = [], {}, []
        self.closest = np.inf
        self.margin = np.inf
        self.body_gap = np.inf

    def record(self, sim, frame):
        t = sim.tick*DT
        p = sim.trace[-1]
        # Euclidean distance to the closest occupied cube surface. The nearest
        # centre provides an upper bound for pruning all other cubes.
        tree, r = sim.scene.tree, sim.scene.resolution/2
        # Include the nearest inflated box in L-infinity as well.
        radius = max(tree.query(p)[0]+np.sqrt(3)*r,
                     tree.query(p,p=np.inf)[0]+np.ptp(HALF)+1e-9)
        near = sim.scene.points[tree.query_ball_point(p, radius, p=np.inf)]
        delta = abs(near-p)-r
        for key, observation in frame.items():
            center, size = observation[:2]
            if isinstance(observation, Pendulum):
                mid, half = tether_box(np.asarray(center), np.asarray(observation.pivot))
                delta = np.vstack((delta, abs(p-mid)-half))
            self.truth[sim.tick,key] = center
            obj = sim.tracks[key]
            if obj.sphere:
                radius = size[0]/2
                self.closest = min(self.closest, max(0., np.linalg.norm(p-center)-radius))
                self.margin = min(self.margin, sphere_gap(p-center, HALF, radius))
                self.body_gap = min(self.body_gap, sphere_gap(p-center, [.185,.185,.125], radius))
            else:
                delta = np.vstack((delta, abs(p-center)-np.array(size)/2))
            for k, pred in enumerate(obj.path):
                self.forecasts.append((sim.tick,key,k,*pred,obj.model,obj.sigma[k]))
        self.closest = min(self.closest, np.linalg.norm(np.maximum(delta,0.),axis=1).min())
        self.margin = min(self.margin, (delta-HALF).max(axis=1).min())
        self.body_gap = min(self.body_gap, (delta-[.185,.185,.125]).max(axis=1).min())
        v,a,j = [sim.tr.derivative(sim.elapsed,i) for i in (1,2,3)]
        self.rows.append([t,*p,*v,*a,j@j,sim.phase,sim.ttc,sim.selected,sim.backup is not None])

    def save(self, sim, out, case, seed, obstacle_seed):
        out.mkdir(parents=True, exist_ok=True)
        write_csv(out/'trajectory.csv','time_s x y z vx vy vz ax ay az jerk_squared state ttc route backup_ready',self.rows)
        write_csv(out/'truth.csv','tick id x y z',((*idx,*p) for idx,p in self.truth.items()))
        write_csv(out/'prediction.csv','tick id lead_ticks x y z model padding_m',self.forecasts)
        errors = [(k,np.linalg.norm(np.array(pos[:3])-self.truth[i+k,key]))
                  for i,key,k,*pos in self.forecasts if k and (i+k,key) in self.truth]
        def mean(values):
            return float(np.mean(values)) if values else None
        d = np.array([r[:11] for r in self.rows])
        times = sim.costs
        result = dict(case=case, seed=seed, obstacle_seed=obstacle_seed, horizon_s=sim.steps*DT,
                      phase=sim.phase, time_s=sim.tick*DT, length_m=np.linalg.norm(
                          np.diff(d[:,1:4],axis=0),axis=1).sum(),
                      peak_speed=np.linalg.norm(d[:,4:7],axis=1).max(),
                      peak_accel=np.linalg.norm(d[:,7:10],axis=1).max(),
                      peak_vz=abs(d[:,6]).max(), peak_z=d[:,3].max(),
                      min_center_surface_m=self.closest, min_margin_m=self.margin,
                      collision=bool(self.body_gap<=0), success=bool(sim.phase=='GOAL' and self.margin>0),
                      ade_m=mean([e for _,e in errors]), fde_m=mean([e for k,e in errors if k==sim.steps]),
                      jerk_integral=np.trapz(d[:,10],d[:,0]),
                      mean_ms=mean(times), max_ms=max(times,default=None),
                      p95_ms=np.percentile(times,95) if times else None,
                      p99_ms=np.percentile(times,99) if times else None,
                      first_conflict_s=next((r[0] for r in self.rows if r[12] is not None),None),
                      backups_ready=sim.backup_count,
                      backups_used=sum(e.get('prepared',False) for e in sim.events if e['state']=='BRAKING'),
                      plans=sim.attempts, switches=sim.switches, brakes=sim.brakes, cancels=sim.cancels)
        (out/'events.json').write_text(json.dumps(sim.events,indent=2,default=float))
        (out/'result.json').write_text(json.dumps(result,indent=2,default=float))
        return result


def baseline(old, case, seed):
    # Original online_sim has its own clock and defaults. Feed exactly the
    # same sensor sequence, never the predictive planner's decisions.
    old.reset()
    frames = observations(case, seed)
    def legacy_frame(tick):
        frame = next(frames)
        for key, obs in list(frame.items()):
            if isinstance(obs, Pendulum):
                mid, half = tether_box(np.asarray(obs.center), np.asarray(obs.pivot))
                frame[key] = (obs.center, obs.size)
                frame[key+100] = (mid.tolist(), (2*half).tolist())
        return frame
    old.frame = legacy_frame
    for _ in range(650):
        old.advance()
        if old.pending:
            old.pending.result()
        if old.phase in ('GOAL','CONFLICT','HOLD'):
            break
    return old.phase,old.tick*DT,old.switches,old.brakes


def batch(data, seed, obstacle_seed, horizon, out):
    scene = VoxelScene(data)
    initial = plan_trajectory(data, seed=seed, scene=scene, max_speed=.5)
    old = Simulation(data,'clear',seed,obstacle_seed)
    rows = []
    try:
        for case in CASES:
            for mode in ('predictive','next_tick'):
                sim = Experiment(scene,initial,seed,horizon,realtime=False,reactive=mode=='next_tick')
                log = Log()
                try:
                    for frame in observations(case,obstacle_seed):
                        sim.step(frame)
                        log.record(sim,frame)
                        if sim.done:
                            break
                finally:
                    sim.pool.shutdown()
                result = log.save(sim,out/case/mode,case,seed,obstacle_seed)
                rows.append([case,mode,sim.phase,sim.tick*DT,sim.switches,sim.brakes,
                             result['mean_ms'],result['min_margin_m'],result['success']])
            rows.append([case,'original',*baseline(old,case,obstacle_seed),None,None,None])
            print(*rows[-3:],flush=True)
    finally:
        old.pool.shutdown()
    write_csv(out/'comparison.csv','case mode phase time_s switches brakes mean_ms margin_m success',rows)
