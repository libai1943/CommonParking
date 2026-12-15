"""Adapt the published HOPE SAC policy to the frozen CommonParking scenes."""
import argparse
import json
import math
import os
import pickle
from pathlib import Path
import sys
import time

os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
os.environ.setdefault('SDL_AUDIODRIVER', 'dummy')
os.environ.setdefault('CUDA_VISIBLE_DEVICES', '')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--cases', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--trials', type=int, default=30)
    parser.add_argument('--budget-s', type=float, default=100)
    parser.add_argument('--max-steps', type=int, default=2000)
    parser.add_argument('--padding', type=float, default=10)
    parser.add_argument('--checkpoint', type=str, default='HOPE_SAC1.pt')
    parser.add_argument('--arrival-m', type=float, default=.01)
    parser.add_argument('--arrival-deg', type=float, default=1)
    parser.add_argument('--case-id', type=int, choices=range(1,13))
    parser.add_argument('--trial-id', type=int, choices=range(1,31))
    args = parser.parse_args()
    from hashlib import sha256
    manifest = json.loads((Path(__file__).parent / 'checkpoint.json').read_text(encoding='utf-8'))
    if args.checkpoint != manifest['checkpoint']:
        raise ValueError('This protocol uses the published SAC1 policy.')
    ckpt = args.source.resolve() / 'model/ckpt' / args.checkpoint
    if sha256(ckpt.read_bytes()).hexdigest() != manifest['sha256']:
        raise ValueError('The SAC1 checkpoint does not match this protocol.')
    sys.path.insert(0, str(args.source.resolve()))
    import configs
    import numpy as np
    import torch
    from scipy.io import loadmat
    from shapely.geometry import LinearRing

    torch.set_num_threads(1)
    # Apply the common steering bound before constructing discrete actions or
    # importing modules that copy the physical settings.
    configs.TOLERANT_TIME = args.max_steps
    # Same common 1 cm planning envelope; wheelbase and actuator limits stay fixed.
    configs.FRONT_HANG = .96 + .01
    configs.REAR_HANG = .929 + .01
    configs.WIDTH = 1.942 + .02
    configs.LENGTH = configs.WHEEL_BASE + configs.FRONT_HANG + configs.REAR_HANG
    configs.VALID_STEER = [-.7, .7]
    configs.VehicleBox = LinearRing([
        (-configs.REAR_HANG, -configs.WIDTH / 2),
        (configs.FRONT_HANG + configs.WHEEL_BASE, -configs.WIDTH / 2),
        (configs.FRONT_HANG + configs.WHEEL_BASE, configs.WIDTH / 2),
        (-configs.REAR_HANG, configs.WIDTH / 2),
    ])
    angles = np.arange(.7, -(.7 + .7 / configs.PRECISION), -.7 / configs.PRECISION)
    angles[np.abs(angles) < 1e-12] = np.finfo(float).eps
    configs.discrete_actions = [[angle, speed] for speed in [1, -1] for angle in angles]
    assert len(configs.discrete_actions) == configs.N_DISCRETE_ACTION

    from env.car_parking_base import CarParking
    from env.env_wrapper import CarParkingWrapper
    from env.map_base import Area
    from env.vehicle import State, Status, Vehicle
    from model.agent.parking_agent import ParkingAgent, RsPlanner
    from model.agent.sac_agent import SACAgent, SACConfig
    from model.state_norm import StateNorm
    from collections import defaultdict

    class CaseMap:
        def __init__(self, data):
            task = data['task']
            self.start = State([task['x0'], task['y0'], task['theta0']])
            self.dest = State([task['xf'], task['yf'], task['thetaf']])
            self.start_box = self.start.create_box()
            self.dest_box = self.dest.create_box()
            obstacle_data = np.atleast_1d(data['obstacle']['obs'])
            vertices = [np.column_stack([o['x'], o['y']]) for o in obstacle_data]
            self.obstacles = [Area(LinearRing(v), 'obstacle', configs.OBSTACLE_COLOR)
                              for v in vertices]
            points = np.vstack([np.asarray(self.start_box.coords),
                                np.asarray(self.dest_box.coords), *vertices])
            self.xmin, self.ymin = points.min(axis=0) - args.padding
            self.xmax, self.ymax = points.max(axis=0) + args.padding

        def reset(self, *_):
            return self.start

    class RecordingVehicle(Vehicle):
        def reset(self, state):
            super().reset(state)
            self.primitives = []

        def step(self, action, step_time=configs.NUM_STEP):
            info = super().step(action, step_time)
            mileage = self.state.speed * self.kinetic_model.step_len * step_time
            curvature = math.tan(self.state.steering) / configs.WHEEL_BASE
            # Same bicycle dynamics, exact constant-curvature integration instead of
            # accumulating forward-Euler drift before exporting exact arc primitives.
            previous = info[0]
            heading = previous.heading + mileage * curvature
            if abs(curvature) < 1e-12:
                dx, dy = mileage * math.cos(previous.heading), mileage * math.sin(previous.heading)
            else:
                dx = (math.sin(heading) - math.sin(previous.heading)) / curvature
                dy = -(math.cos(heading) - math.cos(previous.heading)) / curvature
            self.state = State([previous.loc.x + dx, previous.loc.y + dy, heading,
                                self.state.speed, self.state.steering])
            self.box = self.state.create_box()
            self.trajectory[-1] = self.state
            self.tmp_trajectory[-1] = self.state
            self.primitives.append([float(mileage), curvature])
            return info

        def retreat(self, info):
            super().retreat(info)
            self.primitives.pop()

    class FastClock:
        def tick(self, *_):
            return 0

    class CommonPoseParking(CarParking):
        def _check_arrived(self):
            q = self.vehicle.state
            g = self.map.dest
            angle = math.atan2(math.sin(q.heading-g.heading), math.cos(q.heading-g.heading))
            return (abs(q.loc.x-g.loc.x) <= args.arrival_m and abs(q.loc.y-g.loc.y) <= args.arrival_m
                    and abs(angle) <= args.arrival_deg*math.pi/180)

    env_raw = CommonPoseParking(render_mode='rgb_array', verbose=False)
    env_raw.clock = FastClock()
    env_raw.vehicle = RecordingVehicle()
    env = CarParkingWrapper(env_raw)
    agent = SACAgent({
        'discrete': False, 'observation_shape': env.observation_shape,
        'action_dim': env.action_space.shape[0], 'hidden_size': 64,
        'activation': 'tanh', 'dist_type': 'gaussian', 'save_params': False,
        'actor_layers': configs.ACTOR_CONFIGS, 'critic_layers': configs.CRITIC_CONFIGS,
    })
    # The published checkpoint contains actor weights, normalization state
    # and optimizer bookkeeping. Only the required published types may load.
    checkpoint = args.source.resolve() / 'model/ckpt' / args.checkpoint
    allowed = [SACConfig, StateNorm, torch.optim.Adam, dict, defaultdict,
               np.core.multiarray._reconstruct, np.ndarray, np.dtype,
               type(np.dtype('float32')), type(np.dtype('float64'))]
    class CheckpointPickle:
        __name__ = 'hope_checkpoint'

        class Unpickler(pickle.Unpickler):
            def find_class(self, module, name):
                types = {f'{c.__module__}.{c.__name__}': c for c in allowed}
                types['numpy.core.multiarray._reconstruct'] = np.core.multiarray._reconstruct
                types['numpy.ndarray'] = np.ndarray
                types['numpy.dtype'] = np.dtype
                types.update({
                    'torch._utils._rebuild_tensor_v2': torch._utils._rebuild_tensor_v2,
                    'torch._utils._rebuild_parameter': torch._utils._rebuild_parameter,
                    '_codecs.encode': lambda value, encoding: value.encode(
                        'latin1' if encoding == 'latin1' else 'ascii'),
                    '__builtin__.dict': dict,
                    'collections.OrderedDict': __import__('collections').OrderedDict,
                    'builtins.set': set,
                })
                key = f'{module}.{name}'
                if key not in types:
                    raise pickle.UnpicklingError(f'Unsupported checkpoint type {key}')
                return types[key]
    weights = torch.load(str(checkpoint), map_location='cpu',
                         pickle_module=CheckpointPickle, weights_only=False)
    agent.actor_net.load_state_dict(weights['actor_net'])
    agent.log_std.data.copy_(weights['log'])
    agent.state_normalize = weights['state_norm']
    agent.actor_net.eval()
    planner = ParkingAgent(agent, RsPlanner(configs.STEP_LENGTH * configs.NUM_STEP * 2.5))
    args.output.mkdir(parents=True, exist_ok=True)

    with torch.no_grad():
        for trial in ([args.trial_id] if args.trial_id else range(1, args.trials + 1)):
            for case_id in ([args.case_id] if args.case_id else range(1, 13)):
                destination = args.output / f'HOPE_{case_id:02}_{trial:02}.json'
                if destination.exists():
                    continue
                seed = 261210000 + 100 * case_id + trial
                np.random.seed(seed)
                torch.manual_seed(seed)
                env.action_space.seed(seed)
                data = loadmat(args.cases / f'Case{case_id:02}.mat', simplify_cells=True)['caseData']
                env_raw.map = CaseMap(data)
                planner.reset()
                started = time.perf_counter()
                obs = env.reset()
                previous = obs['target']
                for step in range(1, configs.TOLERANT_TIME + 1):
                    if time.perf_counter() - started >= args.budget_s:
                        break
                    action, _ = planner.choose_action(obs)
                    if np.array_equal(previous, obs['target']):
                        action = env.action_space.sample()
                    previous = obs['target']
                    obs, _, done, info = env.step(action)
                    if info['path_to_dest'] is not None:
                        planner.set_planner_path(info['path_to_dest'])
                    if done:
                        break
                status = info['status']
                result = {
                    'case_id': case_id, 'trial': trial, 'seed': seed, 'checkpoint': args.checkpoint, 'padding_m': args.padding,
                    'seconds': time.perf_counter() - started,
                    'status': status.name if time.perf_counter()-started <= args.budget_s else 'PLANNING_DEADLINE',
                    'success': status == Status.ARRIVED and time.perf_counter()-started <= args.budget_s,
                    'budget_ms': int(args.budget_s * 1000), 'arrival_criterion': {'position_per_axis_m': args.arrival_m, 'heading_deg': args.arrival_deg},
                    'primitives': [p for p in env_raw.vehicle.primitives if abs(p[0]) > 1e-10],
                    'last_pose': env_raw.vehicle.state.get_pos(),
                }
                temporary = destination.with_suffix('.tmp')
                temporary.write_text(json.dumps(result, allow_nan=False), encoding='utf-8')
                temporary.replace(destination)
                print(case_id, trial, status.name, round(result['seconds'], 3), flush=True)
    env.close()


if __name__ == '__main__':
    main()
