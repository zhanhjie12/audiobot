"""C08 deterministic, fail-closed audit for the only motion tool.

The LLM never supplies map bounds, obstacles, battery readings or time limits.
Those values come from trusted application state. A plan is accepted only when
every step passes every applicable rule, before any motor command is sent.
"""
from __future__ import annotations

import math


def _number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def audit_plan(steps, objects, robot, *, bounds, obstacles=(), min_battery_pct=15,
               speed_mps=0.18, time_budget_s=30):
    """Return ``ok`` plus structured rule evidence for the full plan.

    Bounds and obstacles are map-frame metres. Each obstacle is a circle
    ``(x, y, radius)``; the caller must supply a current trusted costmap view.
    An unavailable map must be represented by ``bounds=None`` and is rejected.
    """
    checks = []

    def add(rule, ok, evidence, remedy):
        checks.append({'rule': rule, 'ok': bool(ok), 'evidence': evidence,
                       'remedy': '' if ok else remedy})

    valid_steps = isinstance(steps, list) and len(steps) == 1
    if valid_steps:
        valid_steps = all(isinstance(step, dict) and set(step) == {'tool', 'target_id'} and
                          step['tool'] == 'navigate_to_target' and
                          isinstance(step['target_id'], str) and 0 < len(step['target_id']) <= 100
                          for step in steps)
    add('schema', valid_steps,
        {'steps': len(steps) if isinstance(steps, list) else None,
         'allowed_tool': 'navigate_to_target', 'allowed_fields': ['tool', 'target_id']},
        '当前执行器一次只接受一个目标；只提交包含 target_id 的白名单步骤，速度不能由模型指定')
    if not valid_steps:
        return {'ok': False, 'checks': checks, 'estimated_time_s': None}

    map_ok = (isinstance(bounds, (tuple, list)) and len(bounds) == 4 and
              all(_number(v) for v in bounds) and bounds[0] < bounds[2] and bounds[1] < bounds[3])
    obstacle_ok = all(isinstance(o, (tuple, list)) and len(o) == 3 and
                      all(_number(v) for v in o) and o[2] >= 0 for o in obstacles)
    if not obstacle_ok:
        map_ok = False
    available = [{'target_id': obj.get('target_id'), 'label': obj.get('label'),
                  'state': obj.get('state')} for obj in objects if isinstance(obj, dict)]
    total_time = 0.0
    pose = robot.get('telemetry') if isinstance(robot, dict) else None
    pose_ok = isinstance(pose, dict) and _number(pose.get('x')) and _number(pose.get('y'))

    for index, step in enumerate(steps):
        matches = [obj for obj in objects if obj.get('target_id') == step['target_id']]
        target = matches[0] if len(matches) == 1 else None
        fresh = target is not None and target.get('state') == 'fresh'
        add('semantic_target', fresh,
            {'step': index, 'requested': step['target_id'], 'available': available,
             'state': target.get('state') if target else None},
            '重新观测目标，并从当前有效 target_id 中选择唯一目标')
        domain_ok = target is not None and all(_number(target.get(k)) for k in ('x', 'y'))
        domain_ok = domain_ok and isinstance(target.get('label'), str) and bool(target['label'].strip())
        add('parameter_domain', domain_ok,
            {'step': index, 'target': {k: target.get(k) for k in ('label', 'x', 'y')} if target else None},
            '提供有限的地图坐标和已登记的语义标签；不要指定额外速度')
        if not domain_ok:
            continue
        x, y = target['x'], target['y']
        in_bounds = map_ok and bounds[0] <= x <= bounds[2] and bounds[1] <= y <= bounds[3]
        blocked = obstacle_ok and any(math.hypot(x - ox, y - oy) <= radius
                                      for ox, oy, radius in obstacles)
        add('costmap', in_bounds and not blocked,
            {'step': index, 'goal': [x, y], 'bounds': list(bounds) if map_ok else None,
             'obstacle_overlap': blocked},
            '更新当前代价地图，并选择地图内没有障碍的目标点')
        if pose_ok and _number(speed_mps) and speed_mps > 0:
            total_time += math.hypot(x - pose['x'], y - pose['y']) / speed_mps
            pose = {'x': x, 'y': y}
        else:
            total_time = math.inf

    battery = robot.get('telemetry', {}).get('battery_pct') if isinstance(robot, dict) else None
    resource_ok = (_number(battery) and battery >= min_battery_pct and
                   _number(total_time) and total_time <= time_budget_s)
    add('resource', resource_ok,
        {'battery_pct': battery, 'minimum_battery_pct': min_battery_pct,
         'estimated_time_s': round(total_time, 2) if math.isfinite(total_time) else None,
         'time_budget_s': time_budget_s},
        '充电、缩短路线或调整经实测确认的任务时间预算')
    return {'ok': all(check['ok'] for check in checks), 'checks': checks,
            'estimated_time_s': round(total_time, 2) if math.isfinite(total_time) else None}
