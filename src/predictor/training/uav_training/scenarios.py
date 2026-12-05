"""Complex maneuver suite with ideal attitude control and forward translation.

Not a rotor/motor simulator: a lagged, rate-limited attitude controller tracks
specific force. Integrate SO(3) and p/v at 100 Hz, observe at 50 Hz.
"""
import hashlib
import json
from pathlib import Path
import numpy as np
from .geometry import exp, log, quaternion

FAMILIES = ('multisine', 'chirp', 'stop_go', 'slalom', 'helix',
            'switchback', 'climb_dive', 'mixed')
HELD_OUT = ('helix', 'switchback')
GENERALIZATION_COUNTS = {'train': 36, 'val': 12, 'test': 24, 'ood': 24,
                         'unseen': 24, 'noise': 24}


def velocity_command(t, family, phase, scale):
    u = t * scale
    p = phase
    multisine = np.array([2*np.sin(.7*u+p[0])+.7*np.sin(1.9*u+p[1]),
                         1.8*np.sin(1.1*u+p[1])+.6*np.cos(2.3*u+p[2]),
                         .7*np.sin(.8*u+p[2])+.3*np.sin(2.1*u)])
    chirp = np.array([2*np.sin(.3*u+.055*u*u+p[0]),
                     2*np.cos(.5*u+.07*u*u+p[1]), .9*np.sin(.4*u+.04*u*u)])
    # Smooth transitions, including near-stops and reversals; no position jumps.
    gate = .5*(1+np.tanh(3*np.sin(.85*u+p[0])))
    stop = gate*np.array([2.5*np.cos(.25*u+p[1]), 2*np.sin(.4*u+p[2]), .5*np.sin(u)])
    slalom = np.array([1.6+.6*np.sin(.45*u), 2.2*np.sin(1.5*u+p[0]), .6*np.sin(.7*u+p[1])])
    helix = np.array([2.3*np.cos(.7*u+p[0]), 2.3*np.sin(.7*u+p[0]), .9*np.sin(.45*u+p[2])])
    switch = np.array([2.4*np.tanh(2*np.sin(.7*u+p[0])),
                       1.8*np.tanh(2*np.sin(1.1*u+p[1])), .5*np.sin(u)])
    climb = np.array([1.2*np.sin(.8*u+p[0]), 1.3*np.cos(1.2*u+p[1]),
                      1.5*np.tanh(2*np.sin(.9*u+p[2]))])
    commands = dict(zip(FAMILIES[:-1], (multisine, chirp, stop, slalom, helix, switch, climb)))
    if family == 'mixed':
        a = .5*(1+np.tanh(1.2*(u-6)))
        b = .5*(1+np.tanh(1.2*(u-11)))
        return (1-a)*slalom+a*(1-b)*switch+a*b*chirp
    return commands[family]


def simulate(seed, family, duration=16., shifted=False):
    if family not in FAMILIES or duration < 6 or not np.isfinite(duration):
        raise ValueError('Unknown family or duration shorter than 6 seconds')
    rng = np.random.default_rng(seed)
    phase = rng.uniform(-np.pi, np.pi, 4)
    scale = float(rng.uniform(.8, 1.2)*(1.6 if shifted else 1))
    amplitude = float(rng.uniform(.8, 1.3))
    drag = float(rng.uniform(.12, .22) if shifted else rng.uniform(.02, .08))
    wind = rng.uniform(-.4, .4, 3)*(2 if shifted else 1)
    p = rng.uniform([-2,-2,18], [2,2,22]); v = rng.uniform(-.3,.3,3)
    r = exp(rng.uniform(-.05,.05,3)); dt = .01
    positions=[]; rotations=[]; velocities=[]; accelerations=[]; rates=[]; thrusts=[]
    times = np.arange(round(duration/dt)+1)*dt
    for i, now in enumerate(times):
        cmd = amplitude*velocity_command(now, family, phase, scale)
        desired_a = 1.5*(cmd-v)
        force = desired_a + np.array([0,0,9.8])
        # Limit tilt and positive thrust while retaining a continuous command.
        force[2] = np.clip(force[2], 5., 15.)
        force[:2] = 6*np.tanh(force[:2]/6)
        z = force/np.linalg.norm(force)
        yaw = phase[3]+.5*now+.7*np.sin(.6*now*scale+phase[0])
        heading = np.array([np.cos(yaw),np.sin(yaw),0])
        y = np.cross(z,heading); y /= np.linalg.norm(y)
        desired_r = np.column_stack((np.cross(y,z),y,z))
        omega = log(r.T@desired_r)/.18
        omega *= min(1., 2.5/max(np.linalg.norm(omega),1e-12))
        mid = r@exp(.5*dt*omega)
        thrust = float(np.clip(force@mid[:,2], 2., 22.))
        gust = (.35 if shifted else .12)*np.array([np.sin(1.3*now+phase[1]),
                      np.sin(.9*now+phase[2]), .3*np.sin(1.7*now)])
        a = thrust*mid[:,2]-[0,0,9.8]-drag*(v-wind)+gust
        if i%2 == 0:
            positions.append(p.copy()); rotations.append(r.copy()); velocities.append(v.copy())
            accelerations.append(a.copy()); rates.append(omega.copy()); thrusts.append(thrust)
        p = p+dt*v+.5*dt*dt*a; v = v+dt*a; r = r@exp(dt*omega)
    meta = {'family':family, 'phase':phase.tolist(), 'frequency_scale':scale,
            'amplitude_scale':amplitude, 'drag':drag, 'wind':wind.tolist(), 'shifted':shifted}
    return {'t':times[::2], 'truth':np.asarray(positions), 'rotation':np.asarray(rotations),
            'velocity':np.asarray(velocities), 'acceleration':np.asarray(accelerations),
            'body_rate':np.asarray(rates), 'specific_thrust':np.asarray(thrusts)}, meta


def generate(root, duration=16., counts=None, seed=42, generalization=False):
    default_counts = GENERALIZATION_COUNTS if generalization else {
        'train': 24, 'val': 8, 'test': 24, 'ood': 24}
    counts = default_counts if counts is None else counts
    if set(counts) != set(default_counts) or any(n < 1 for n in counts.values()):
        raise ValueError(f'Require positive flight counts for {tuple(default_counts)}')
    seen = tuple(family for family in FAMILIES if not generalization or family not in HELD_OUT)
    families = {split: HELD_OUT if split == 'unseen' else seen for split in counts}
    noise_seeds = {split: [0] if split in ('train', 'val') else [0, 1, 2] for split in counts}
    noise = {split: (.30, .10) if split == 'noise' else (.15, .05) for split in counts}
    root = Path(root)
    root.mkdir(parents=True, exist_ok=False)
    manifest = {
        'generator': 'lagged rate-limited attitude tracking with 100 Hz p/v/SO(3) integration',
        'limitations': 'Synthetic pose noise and idealized dynamics. No rotor or camera model.',
        'dt': .02, 'integration_dt': .01, 'duration': duration, 'split_seed': seed,
        'position_std': .15, 'attitude_std': .05, 'families': list(FAMILIES),
        'counts': counts, 'families_by_split': families, 'noise_seeds': noise_seeds,
        'observation_noise_by_split': noise, 'flights': {},
    }
    for split_index, split in enumerate(default_counts):
        (root / split).mkdir()
        position_std, attitude_std = noise[split]
        for index in range(counts[split]):
            trajectory_seed = seed + 10000 * split_index + index
            allowed = families[split]
            data, metadata = simulate(trajectory_seed, allowed[index % len(allowed)], duration, split == 'ood')
            flight = f'{split}_{index:03d}'
            truth_hash = hashlib.sha256(np.ascontiguousarray(data['truth']).tobytes()).hexdigest()
            for noise_seed in noise_seeds[split]:
                rng = np.random.default_rng(trajectory_seed * 10 + noise_seed)
                rotation_noise = rng.normal(0, attitude_std, (len(data['t']), 3))
                noisy = data['rotation'] @ np.stack([exp(value) for value in rotation_noise])
                position = data['truth'] + rng.normal(0, position_std, data['truth'].shape)
                pose = np.column_stack((position, np.stack([quaternion(r) for r in noisy])))
                path = root / split / f'{flight}_n{noise_seed}.npz'
                np.savez_compressed(path, **data, pose=pose)
                manifest['flights'][path.stem] = dict(
                    metadata, split=split, trajectory_id=flight, trajectory_seed=trajectory_seed,
                    noise_seed=noise_seed, truth_sha256=truth_hash,
                    sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    (root / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
