"""MuJoCo physics behind the existing per-car coordination/control boundary."""
from __future__ import annotations

from collections import Counter, deque
from dataclasses import asdict, replace
from itertools import combinations
import math
import time

import mujoco
import numpy as np

from . import robot_visuals
from .scene import build_model_xml
from .map_profiles import scale_for
from .map_sites import surface_segments, surface_excess
from coord_core.agent import Agent, actuation_delay_steps
from coord_core.messages import LockKind, LockMsg
from coord_ros.bridge import AgentRunner, DriveCommand
from fastsim.channel import Channel


class MuJoCoExperiment:
    def __init__(self, scenario, extra, params, *, seed=0, delay='const:0', loss='none', variant='full', visual_model='shaili', pointcloud=False, map_profile='full',
                 fleet='uniform'):
        if extra.get('motion_contract') not in (None, 'forward_lane_stopping_tubes'):
            raise ValueError('Unknown scene motion contract')
        if not math.isclose(extra.get('map_site', {}).get('map_scale', 1.), scale_for(map_profile)):
            raise ValueError('Route/map scale mismatch; load definition with the same map_profile')
        if [c.id for c in scenario.cars] != [0, 1, 2]:
            raise ValueError('The three-car runner requires exactly car IDs 0, 1, 2')
        self.scenario, self.extra, self.params = scenario, extra, params
        self.seed, self.delay, self.loss, self.variant = seed, delay, loss, variant
        self.visual_model = visual_model
        self.pointcloud = pointcloud
        self.map_profile = map_profile
        self.fleet = fleet
        self.robots = dict(zip((c.id for c in scenario.cars), robot_visuals.fleet(fleet)))
        self.radii = {cid: robot_visuals.radius(name, params) for cid, name in self.robots.items()}
        self._surface = surface_segments(extra.get('map_site', {}).get('road_indices', []), map_profile)
        self.max_surface_excess = 0.
        self.surface_violation_steps = 0
        self.xml = build_model_xml(scenario, extra, params, visual_model=visual_model, pointcloud=pointcloud, map_profile=map_profile,
                                   fleet=fleet)
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        ratio = params.dt / self.model.opt.timestep
        if not math.isclose(ratio, round(ratio), abs_tol=1e-9):
            raise ValueError('Control period must be an integer multiple of physics timestep')
        self.substeps = int(round(ratio))
        self.runners = {c.id: AgentRunner(Agent(c.id, c.path, scenario.regions, params,
                                                 variant=variant, v_des=c.v_des, radius=self.radii[c.id],
                                                 public_routes=(scenario.paths if extra.get('motion_contract')
                                                     == 'forward_lane_stopping_tubes' else None)),
                                         scenario.paths[c.path], params) for c in scenario.cars}
        self.qpos, self.qvel, self.actuators, self.bodies = {}, {}, {}, {}
        lag = actuation_delay_steps(params)
        self.pending, self.applied, self.commands = {}, {}, {}
        for c in scenario.cars:
            joints = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f'car{c.id}_{axis}')
                      for axis in ('x', 'y', 'yaw')]
            self.qpos[c.id] = self.model.jnt_qposadr[joints]
            self.qvel[c.id] = self.model.jnt_dofadr[joints]
            self.actuators[c.id] = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, f'car{c.id}_{axis}')
                                    for axis in ('x', 'y', 'yaw')]
            self.bodies[c.id] = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f'car{c.id}')
            path = scenario.paths[c.path]
            yaw = path.heading(c.s0)
            self.data.qpos[self.qpos[c.id]] = [*path.pos(c.s0), yaw]
            self.data.qvel[self.qvel[c.id]] = [c.v0 * math.cos(yaw), c.v0 * math.sin(yaw), 0.]
            zero = DriveCommand(0., 0., c.v0, 0., 0., 0.)
            self.pending[c.id] = deque([zero] * lag)
            self.applied[c.id] = self.commands[c.id] = zero
        mujoco.mj_forward(self.model, self.data)
        self.channel = Channel(np.random.default_rng(seed), self.runners, delay=delay, loss=loss)
        self.diags = {}
        self.rows, self.snapshots = [], []
        self.finished_at, self.request_times = {}, {}
        self.request_peer_ids = {}
        self.counters = Counter()
        self.reason_counts = Counter()
        self.min_body_gap = math.inf
        self.min_clearance = math.inf
        self.max_lane_error = 0.
        self.max_accel_norm = 0.
        self._gap_bad, self._disc_bad = {}, {}
        self._mutex_s = 0.
        self._brake_speed = None
        self._all_stopped_s = 0.
        self._previous_velocity = {cid: self.data.qvel[self.qvel[cid]][:2].copy() for cid in self.runners}
        self._next_snapshot = 0.
        self.started = time.monotonic()

    def measurement(self, cid, t):
        """Per-car state boundary; a future hardware adapter supplies this contract."""
        x, y, yaw = map(float, self.data.qpos[self.qpos[cid]])
        vx, vy, _ = map(float, self.data.qvel[self.qvel[cid]])
        return x, y, yaw, vx, vy, t

    def control_tick(self, t):
        for cid, messages in self.channel.deliver(t).items():
            for message in messages:
                self.runners[cid].push(message)
        event = self.extra.get('event', {})
        braking = event.get('type') == 'hard_brake' and t >= event['at_s']
        for cid, runner in self.runners.items():
            x, y, yaw, vx, vy, stamp = self.measurement(cid, t)
            forward = vx * math.cos(yaw) + vy * math.sin(yaw)
            own = runner.set_pose(x, y, yaw, forward, stamp=stamp)
            if braking and cid == event['car_id']:
                runner.agent.nominal.v_des = 0.
                if self._brake_speed is None:
                    self._brake_speed = math.hypot(vx, vy)
            command, outbox, diag = runner.tick(t)
            control_command = command
            if braking and cid == event['car_id']:
                # Exogenous leader stop is the test event, not an extra safety controller.
                command = replace(command, accel=-self.params.vehicle.a_brake,
                                  speed=0., lateral_speed=0., yaw_rate=0.)
            self.commands[cid], self.diags[cid] = command, diag
            self.pending[cid].append(command)
            if own.finished and cid not in self.finished_at:
                self.finished_at[cid] = t
            for message, dst in outbox:
                if isinstance(message, LockMsg) and message.kind is LockKind.REQUEST:
                    self.request_times.setdefault(cid, t)
                    self.request_peer_ids.setdefault(cid, runner.agent.peers.ids())
                self.channel.send(message, cid, dst, t)
            self.counters['qp_infeasible_ticks'] += diag['cbf'] == 'INFEASIBLE_FALLBACK'
            detail = diag.get('cbf_details', {})
            self.reason_counts[detail.get('reason', diag['cbf'])] += 1
            self.rows.append({'time_s': t, 'car_id': cid, 'x': x, 'y': y, 'yaw': yaw,
                              'vx': vx, 'vy': vy, 'speed_mps': math.hypot(vx, vy), 's': own.s,
                              'command_speed': command.speed, 'command_lateral': command.lateral_speed,
                              'command_yaw_rate': command.yaw_rate, 'cbf_accel': control_command.accel,
                              'commanded_accel': command.accel,
                              'test_brake_override': braking and cid == event.get('car_id'),
                              'applied_speed': self.applied[cid].speed,
                              'cbf_status': diag['cbf'],
                              'lock_state': next(iter(diag['lock']['regions'].values()))['state']
                                            if diag['lock']['regions'] else 'NONE',
                              'min_h_belief': diag['min_h'], 'finished': own.finished})
            self.max_lane_error = max(self.max_lane_error, abs(runner.tracker.locate(x, y, yaw)[1]))
        for cid in self.runners:
            self.applied[cid] = self.pending[cid].popleft()
        if t >= self._next_snapshot:
            self.snapshots.append((t, self.data.qpos.copy()))
            self._next_snapshot += max(.1, self.scenario.duration / 100.)

    def physics_step(self):
        for cid in self.runners:
            command = self.applied[cid]
            yaw = self.data.qpos[self.qpos[cid][2]]
            c, s = math.cos(yaw), math.sin(yaw)
            lateral = float(np.clip(command.lateral_speed, -.1, .1))
            self.data.ctrl[self.actuators[cid]] = [c*command.speed-s*lateral,
                                                  s*command.speed+c*lateral,
                                                  np.clip(command.yaw_rate, -1., 1.)]
        mujoco.mj_step(self.model, self.data)
        self.record_physics()

    def record_physics(self):
        dt, radii = self.model.opt.timestep, self.radii
        positions = {cid: self.data.qpos[index][:2] for cid, index in self.qpos.items()}
        if self._surface:
            excess = surface_excess(list(positions.values()), self._surface, [radii[cid] for cid in positions])
            self.max_surface_excess = max(self.max_surface_excess, float(np.max(excess)))
            self.surface_violation_steps += bool(np.max(excess) > 1e-6)
        speeds = []
        for cid, index in self.qvel.items():
            velocity = self.data.qvel[index][:2]
            speeds.append(float(np.linalg.norm(velocity)))
            accel = np.linalg.norm(velocity-self._previous_velocity[cid])/dt
            self.max_accel_norm = max(self.max_accel_norm, float(accel))
            self._previous_velocity[cid] = velocity.copy()
        for i, j in combinations(self.runners, 2):
            gap = float(np.linalg.norm(positions[i]-positions[j])) - radii[i] - radii[j]
            clearance = gap-self.params.cbf.d_min
            self.min_body_gap, self.min_clearance = min(self.min_body_gap, gap), min(self.min_clearance, clearance)
            key = (i, j)
            for bad, state, counter in ((gap < -1e-6, self._disc_bad, 'disc_overlap_episodes'),
                                         (clearance < -1e-6, self._gap_bad, 'clearance_violation_episodes')):
                if bad and not state.get(key, False):
                    self.counters[counter] += 1
                state[key] = bad
        for x0, y0, x1, y1 in self.scenario.boxes.values():
            inside = sum(np.linalg.norm(p-np.clip(p, [x0, y0], [x1, y1])) < radii[cid]-1e-8
                         for cid, p in positions.items())
            if inside > 1:
                self._mutex_s += dt
        owners = {body: cid for cid, body in self.bodies.items()}
        contact = False
        for index in range(self.data.ncon):
            pair = self.data.contact[index].geom
            body_ids = self.model.geom_bodyid[pair]
            if any(body in owners for body in body_ids):
                # Ground cannot contact the planar chassis; decorative geoms have collisions disabled.
                contact = True
        self.counters['physical_contact_steps'] += contact
        event = self.extra.get('event', {})
        if event.get('type') == 'hard_brake' and self.data.time >= event['at_s']:
            self._all_stopped_s = self._all_stopped_s + dt if max(speeds) < .02 else 0.
        else:
            self._all_stopped_s = self._all_stopped_s + dt if len(self.finished_at)==3 and max(speeds)<.02 else 0.

    def run(self, *, duration=None, on_step=None):
        horizon = self.scenario.duration if duration is None else duration
        nsteps = int(round(horizon / self.model.opt.timestep))
        for step in range(nsteps):
            if step % self.substeps == 0:
                self.control_tick(step*self.model.opt.timestep)
            self.physics_step()
            if on_step is not None:
                if on_step(self) is False:
                    break
            if self._all_stopped_s >= 1.:
                break
        self.snapshots.append((float(self.data.time), self.data.qpos.copy()))
        return self.summary()

    def summary(self):
        finite = bool(np.isfinite(self.data.qpos).all() and np.isfinite(self.data.qvel).all())
        event = self.extra.get('event', {})
        brake_scene = event.get('type') == 'hard_brake'
        if brake_scene:
            objective = self._brake_speed is not None and self._brake_speed>.1 and self._all_stopped_s >= 1.
        else:
            objective = len(self.finished_at)==3 and self._all_stopped_s >= 1.
        safe = (finite and self.min_clearance >= -1e-6 and self._mutex_s == 0
                and self.counters['physical_contact_steps']==0 and self.surface_violation_steps == 0)
        discovery = all(len(peers)==2 for peers in self.request_peer_ids.values())
        request_span = max(self.request_times.values())-min(self.request_times.values()) if len(self.request_times)==3 else None
        exercised = True
        if self.scenario.name == 'delay_window':
            reference_delay = float(self.delay.split(':')[1]) if self.delay.startswith('const:') else .15
            exercised = request_span is not None and request_span <= reference_delay+1e-9 and reference_delay>0
        return {'scene': self.scenario.name, 'map': 'USC University Park, OSM + USGS 2023', 'mode': 'all_simulated',
                'robot_visual_model': self.visual_model,
                'fleet': self.fleet,
                'robots': {cid: {'robot': name, 'label': robot_visuals.robot(name)['label'],
                                 'footprint_radius_m': self.radii[cid],
                                 'visual_source': (f"{robot_visuals.robot(name)['source']}/{robot_visuals.robot(name)['urdf']}"
                                                   if self.visual_model == 'shaili' else 'primitive shapes')}
                           for cid, name in self.robots.items()},
                'plant_model': 'planar holonomic test dynamics; URDF inertia/steering not imported',
                'car_ids': [0, 1, 2], 'future_physical_car_id': 0,
                'pointcloud_overlay': self.pointcloud,
                'map_profile': self.map_profile,
                'map_scale': self.extra.get('map_site', {}).get('map_scale', 1.),
                'controller_runtime': 'local frozen vendor snapshot',
                'lane_motion_model': (self.extra.get('motion_contract', 'cartesian_handoff')
                                      if self.params.cbf.backend == 'lane_qp' else 'legacy'),
                'routes': 'source-map centerlines / within-road lane offsets; no added roads',
                'map_site': self.extra.get('map_site'),
                'mapped_surface_pass': self.surface_violation_steps == 0,
                'max_mapped_surface_excess_m': self.max_surface_excess,
                'mapped_surface_violation_steps': self.surface_violation_steps,
                'artificial_fixture_count': len(self.extra.get('fixtures', [])),
                'artificial_fixtures': self.extra.get('fixtures', []),
                'backend': self.params.cbf.backend, 'variant': self.variant,
                'seed': self.seed, 'network_delay': self.delay, 'network_loss': self.loss,
                'cbf_connected': True, 'scheduler_connected': self.variant!='cbf_only',
                'hardware_connected': False, 'mujoco_version': mujoco.__version__,
                'simulated_seconds': float(self.data.time), 'wall_seconds': time.monotonic()-self.started,
                'min_body_gap_m': self.min_body_gap, 'min_clearance_m': self.min_clearance,
                'region_overlap_seconds': self._mutex_s,
                'finite_state': finite, 'safety_pass': safe, 'objective_pass': bool(objective),
                'case_exercised': bool(exercised), 'peer_discovery_pass': discovery,
                'pass': bool(safe and objective and exercised and discovery),
                'finished_car_ids': sorted(self.finished_at), 'finished_at': self.finished_at,
                'leader_speed_at_brake_mps': self._brake_speed,
                'settled_seconds': self._all_stopped_s, 'first_request_times': self.request_times,
                'peer_ids_at_first_request': self.request_peer_ids,
                'first_request_span_s': request_span, 'max_lane_error_m': self.max_lane_error,
                'max_observed_acceleration_mps2': self.max_accel_norm,
                'physical_contact_steps': self.counters['physical_contact_steps'],
                'disc_overlap_episodes': self.counters['disc_overlap_episodes'],
                'clearance_violation_episodes': self.counters['clearance_violation_episodes'],
                'qp_infeasible_ticks': self.counters['qp_infeasible_ticks'],
                'cbf_reasons': dict(self.reason_counts),
                'messages': {'sent': self.channel.stats.sent, 'dropped': self.channel.stats.dropped,
                             'delivered': self.channel.stats.delivered},
                'parameters': asdict(self.params)}
