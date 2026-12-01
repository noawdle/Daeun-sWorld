"""ROS-independent autonomous landing supervisor; no invented perception/position.

Motion is executed by Commander (bounded speed, geofence and controlled descent).
A stopped mission never automatically resumes when a hazard disappears.
"""
import math

TERMINAL = ('IDLE', 'HOLD', 'ABORTED', 'TOUCHDOWN')


def fresh(stamp, now, limit=1.0):
    return type(stamp) in (int, float) and math.isfinite(stamp) and -0.2 <= now-stamp <= limit


def perception_ready(p, now):
    return (isinstance(p, dict) and p.get('source') == 'AI' and p.get('models_ready') is True
            and p.get('geometry_ready') is True and fresh(p.get('t'), now)
            and fresh(p.get('capture_wall'), now) and isinstance(p.get('fod'), list))


def pad_valid(p):
    pad = (p or {}).get('landing_pad') or {}
    pos = pad.get('position_m') or {}
    return (pad.get('detected') is True and pad.get('position_valid') is True
            and type(pad.get('conf')) in (int, float) and 0.5 <= pad['conf'] <= 1
            and all(type(pos.get(k)) in (int, float) and math.isfinite(pos[k]) for k in ('x', 'y', 'z')))


def ai_safety(p, now, *, check_fod=True, allow_tracked_pad=False):
    if not perception_ready(p, now):
        return {'decision': 'HOLD', 'reason': 'AI models, camera, geometry or perception unavailable/stale', 'source': 'AI'}
    if check_fod and p['fod']:
        # Unlocalized FOD also blocks landing. Never infer an outside-zone position.
        return {'decision': 'NO_LAND', 'reason': 'FOD detected in camera landing inspection', 'source': 'AI'}
    if not pad_valid(p) and not allow_tracked_pad:
        return {'decision': 'HOLD', 'reason': 'Landing pad position unavailable', 'source': 'AI'}
    return {'decision': 'LAND_OK', 'reason': 'AI landing inspection clear', 'source': 'AI'}


def start_ready(tel, now):
    px4 = (tel or {}).get('px4') or {}
    pos = (tel or {}).get('position_m') or {}
    velocity = (tel or {}).get('velocity_mps') or {}
    manual_hover = ((tel or {}).get('state') == 'OVERRIDE'
                    and px4.get('mode') in ('AUTO_LOITER', 'POSCTL')
                    and all(type(velocity.get(k)) in (int,float) and abs(velocity[k]) < 0.3
                            for k in ('x','y','z')))
    return bool(tel and fresh(tel.get('t_sample'), now) and tel.get('connected') is True
                and tel.get('valid') is True and px4.get('armed') is True
                and px4.get('landed') is False and not px4.get('failsafe')
                and (tel.get('state') in ('HOVER', 'HOLD') or manual_hover)
                and all(type(pos.get(k)) in (int, float) and math.isfinite(pos[k]) for k in ('x','y','z')))


class AutolandCore:
    def __init__(self, search_timeout=8.0, mission_timeout=90.0, max_pad_distance=8.0, sim_fod_from_ground_truth=False):
        self.sim_fod_from_ground_truth = sim_fod_from_ground_truth
        self.search_timeout = search_timeout
        self.mission_timeout = mission_timeout
        self.max_pad_distance = max_pad_distance
        self.state = 'IDLE'
        self.reason = 'Awaiting request'
        self.started = 0.0
        self.target = None
        self.aligned = False
        self.land_sent = False
        self.recheck = False
        self.last_pad_seen = None

    @property
    def active(self):
        return self.state not in TERMINAL

    def start(self, tel, now):
        if self.active or not start_ready(tel, now):
            return False
        self.state, self.reason, self.started = 'REQUESTED', 'Autoland requested', now
        self.target, self.aligned, self.land_sent, self.recheck = None, False, False, False
        self.last_pad_seen = None
        return True

    def stop(self, reason, aborted=False):
        self.state, self.reason = ('ABORTED' if aborted else 'HOLD'), reason
        return {'command': 'HOLD'}

    def terminal_track_valid(self, tel, now):
        """Only finish an already-issued final LAND using a recent measured stationary pad.

        This cannot authorize a new LAND or mask stale camera/FOD/telemetry.
        At contact the pad leaves the field of view before PX4's landed debounce.
        """
        pos = (tel or {}).get('position_m') or {}
        px4 = (tel or {}).get('px4') or {}
        return bool(self.state == 'DESCEND' and self.land_sent and self.aligned and self.target
                    and fresh(self.last_pad_seen, now, 2.0)
                    and fresh((tel or {}).get('t_sample'), now)
                    and tel.get('valid') and tel.get('connected')
                    and (px4.get('mode') == 'AUTO_LAND' or tel.get('state') == 'TOUCHDOWN')
                    and all(type(pos.get(k)) in (int,float) and math.isfinite(pos[k]) for k in ('x','y','z'))
                    and -0.1 <= pos['z']-self.target['z'] <= 0.5
                    and math.hypot(pos['x']-self.target['x'],pos['y']-self.target['y']) <= 0.25)

    def tick(self, tel, p, safety, now):
        if not self.active:
            return None
        px4 = (tel or {}).get('px4') or {}
        if (self.land_sent and fresh((tel or {}).get('t_sample'), now)
                and tel.get('connected') and px4.get('landed') is True):
            self.state, self.reason = 'TOUCHDOWN', 'PX4 land detector confirmed'
            return None
        if (not tel or not fresh(tel.get('t_sample'), now) or not tel.get('connected')
                or not tel.get('valid') or not px4.get('armed') or px4.get('failsafe')):
            return self.stop('Telemetry unavailable or vehicle not ready')
        if tel.get('state') in ('OVERRIDE', 'DISCONNECTED') and not (self.state == 'REQUESTED' and start_ready(tel, now)):
            self.state, self.reason = 'ABORTED', 'Pilot override or PX4 disconnected'
            return None
        if now - self.started > self.mission_timeout:
            return self.stop('Autoland mission timeout')
        if self.state == 'REQUESTED':
            self.state, self.reason = 'SEARCH_PAD', 'Searching at current hover position'
            if tel.get('state') == 'OVERRIDE':
                return {'command': 'GOTO', **tel['position_m']}
            return {'command': 'HOLD'}
        if not perception_ready(p, now):
            return self.stop('AI model/camera/geometry unavailable or stale')
        if pad_valid(p):
            self.last_pad_seen = p['capture_wall']
        if self.state == 'SEARCH_PAD':
            if pad_valid(p):
                self.target = dict(p['landing_pad']['position_m'])
                pos = tel['position_m']
                if math.hypot(self.target['x']-pos['x'], self.target['y']-pos['y']) > self.max_pad_distance:
                    return self.stop('Detected pad exceeds local approach radius')
                self.state, self.reason = 'PAD_DETECTED', 'Landing pad located in world frame'
            elif now-self.started >= self.search_timeout:
                return self.stop('Landing pad search timeout')
            return None
        if not pad_valid(p) and not self.terminal_track_valid(tel, now):
            return self.stop('Landing pad lost or position invalid')
        current = p['landing_pad']['position_m'] if pad_valid(p) else self.target
        if math.hypot(current['x']-self.target['x'], current['y']-self.target['y']) > 0.75:
            return self.stop('Landing pad position changed unexpectedly')
        ai_fod_blocks = p['fod'] and not (tel.get('source') == 'sim' and self.sim_fod_from_ground_truth)
        if safety.get('decision') != 'LAND_OK' or ai_fod_blocks:
            return self.stop(safety.get('reason') if safety.get('decision') != 'LAND_OK' else 'FOD detected')
        if self.state == 'PAD_DETECTED':
            self.state = 'SAFETY_CHECK'
        elif self.state == 'SAFETY_CHECK':
            if self.recheck:
                self.state, self.reason, self.land_sent = 'DESCEND', 'Controlled descent; continuous safety monitoring', True
                return {'command': 'LAND', 'x': self.target['x'], 'y': self.target['y']}
            self.state, self.reason = 'APPROACH_PAD', 'Approaching detected pad'
            return {'command': 'GOTO', 'x': self.target['x'], 'y': self.target['y'], 'z': tel['position_m']['z']}
        elif self.state == 'APPROACH_PAD':
            pos = tel['position_m']
            if math.hypot(pos['x']-self.target['x'], pos['y']-self.target['y']) < 0.25:
                self.state = 'ALIGN_PAD'
        elif self.state == 'ALIGN_PAD':
            pos, vel = tel['position_m'], tel.get('velocity_mps') or {}
            if (math.hypot(pos['x']-self.target['x'], pos['y']-self.target['y']) < 0.25
                    and all(type(vel.get(k)) in (int,float) and abs(vel[k]) < 0.2 for k in ('x','y','z'))):
                self.aligned = self.recheck = True
                self.state, self.reason = 'SAFETY_CHECK', 'Aligned; rechecking landing safety'
        elif self.state == 'DESCEND' and tel.get('state') == 'HOLD':
            return self.stop('Commander safety hold')
        return None

    def status(self):
        return {'state': self.state, 'active': self.active, 'reason': self.reason,
                'pad_world_position': self.target, 'alignment': 'COMPLETE' if self.aligned else 'PENDING',
                'landing_stage': self.state, 'last_pad_observed_at': self.last_pad_seen}
