"""Evaluator-only route checks; no map truth enters a car controller."""
import mujoco
import numpy as np

from coord_core.config import load_params
from .scene import ROOT, definition
from .runner import MuJoCoExperiment
from .map_sites import surface_excess


def check_routes(scene='intersection', spacing=.1, map_profile='full', fleet='uniform'):
    scenario, extra = definition(scene, map_profile)
    return check_scenario_routes(scenario, extra, spacing, map_profile, fleet)


def check_scenario_routes(scenario, extra, spacing=.1, map_profile='full', fleet='uniform'):
    """Preflight candidate geometry before exposing it as a runnable named scene."""
    if not np.isfinite(spacing) or spacing <= 0:
        raise ValueError('Route sampling spacing must be finite and positive')
    params = load_params(ROOT / 'config/params.yaml')
    exp = MuJoCoExperiment(scenario, extra, params, visual_model='primitive', map_profile=map_profile, fleet=fleet)
    model, data = exp.model, exp.data
    reports = []
    for spec in scenario.cars:
        path = scenario.paths[spec.path]
        original = data.qpos[exp.qpos[spec.id]].copy()
        collisions, samples, outside = [], 0, 0.
        edge_clearance = float('inf')
        for s in np.linspace(0., path.length, int(np.ceil(path.length / spacing)) + 1):
            data.qpos[exp.qpos[spec.id]] = [*path.pos(s), path.heading(s)]
            if exp._surface:
                excess = float(surface_excess([path.pos(s)], exp._surface, exp.radii[spec.id])[0])
                outside = max(outside, excess)
                edge_clearance = min(edge_clearance, -excess)
            mujoco.mj_forward(model, data)
            samples += 1
            for index in range(data.ncon):
                contact = data.contact[index]
                bodies = model.geom_bodyid[contact.geom]
                if exp.bodies[spec.id] in bodies and any(model.body_dofnum[b] == 0 for b in bodies):
                    collisions.append({'s': float(s), 'geoms': [model.geom(int(g)).name for g in contact.geom]})
        data.qpos[exp.qpos[spec.id]] = original
        regions = [r for r in scenario.regions if r.crosses(spec.path)]
        before_requests = (all(spec.s0 < r.s_stop(spec.path) - params.lock.approach_horizon
                               for r in regions) if regions else None)
        reports.append({'car_id': spec.id, 'samples': samples, 'static_contacts': collisions,
                        'path_length_m': path.length,
                        'max_mapped_surface_excess_m': outside,
                        'min_mapped_edge_clearance_m': edge_clearance if exp._surface else None,
                        'starts_before_request_horizon': before_requests})
    return {'scene': scenario.name, 'map_profile': map_profile, 'fleet': fleet, 'sample_spacing_m': spacing,
            'scope': 'sampled bounding-cylinder contacts with static map; not a continuous clearance proof',
            'pass': all(not r['static_contacts'] and r['starts_before_request_horizon'] is not False
                        and r['max_mapped_surface_excess_m'] <= 1e-6 for r in reports),
            'routes': reports}
