"""Material (sand) accounting for the dig -> container -> rear-gate cycle, kept free of ROS so it can be unit tested.

WHAT THIS IS: a bookkeeping model of where the sand the rover has taken from the
excavation zone is now, with every quantity in m^3 (reported in litres / kg):

    collected = in_bucket + in_container + delivered_in_target + delivered_outside_target
                + spilled[zone] (excavation / obstacle / construction / start / outside / robot)

checked after EVERY mutation (conservation_error(); a violation is recorded as an event).

WHAT THIS IS NOT: granular physics. Gazebo's sand is rigid and the gate and push plate
move no sand. Every volume is a SIMULATED ESTIMATE from geometry and the labelled
assumptions below; the rulebook scores the berm by a volumetric scan, which nothing
here is. In particular the plate and gate are simulated mechanisms: the discharge model
does not prove that every grain leaves the container.

How sand moves (the caller passes MEASURED conditions; reaching a commanded pose
books nothing by itself):
  scoop            at the measured curl pose: lip inside the excavation zone and low
                   enough to cut, dig site not exhausted. Volume = min(scoop_fill (design
                   estimate), what the bucket can HOLD at the measured pose minus what it
                   already holds, sand left at the site).
  bucket_update    every control tick while the arm moves: sand beyond what the bucket
                   can hold at its measured pose leaves it. If everything leaving the
                   bucket falls into the container (arm_geometry.BucketRetention.
                   releases_into), it is TRANSFERRED (up to the container's room; the rest
                   overflows and is spilled where the rover is); otherwise it is SPILLED in
                   the zone under the bucket. Partial transfers leave the rest in the bucket.
  discharge_*      only with the gate MEASURED open: the container's load at the start of
                   the discharge leaves in proportion to the MEASURED plate travel past the
                   onset point, times discharge_efficiency (the rest is residue that stays
                   in the container). Each increment lands at the measured drop point: in
                   the berm target -> delivered_in_target; elsewhere in the construction
                   zone -> delivered_outside_target; anywhere else -> spilled there.
  every action id is credited at most once (repeated callbacks cannot double-count).

Labelled ASSUMPTIONS: scoop_fill 0.35 L (design estimate from the retention analysis:
0 spills in randomized tracking-error trials, not measured); angle of repose 30 deg
(in arm_geometry); discharge_efficiency 0.97; sand starts leaving the gate when the
plate is within discharge_onset_m of the end of its stroke; berm target placement
(organizers have not given its coordinates).
"""
import math
from dataclasses import dataclass, field

ZONES = ('start', 'obstacle', 'excavation', 'construction')


@dataclass(frozen=True)
class MaterialParams:
    # ASSUMPTION (design estimate, not measured): what one pass puts in the bucket.
    scoop_fill_m3: float = 0.35e-3
    # Usable container volume behind the push plate at home, gate closed, walls full
    # (urdf/chassis.xacro; test_container.py checks it against the URDF).
    container_capacity_m3: float = 27.5e-3
    # Loose dry sand bulk density (ASSUMPTION, typical 1400-1600 kg/m^3); only for kg.
    bulk_density_kg_m3: float = 1500.0
    # Lip must be within this height of the sand surface (z = 0) at the cut pose.
    max_cut_height_m: float = 0.05
    # Dig sites: square cells of the excavation zone, each with cell^2 * depth of sand
    # (rulebook: ~30 cm sand bed; usable depth per site is an ASSUMPTION).
    dig_cell_m: float = 0.25
    max_dig_depth_m: float = 0.15
    # Fraction of the container load the plate pushes out over a full stroke (ASSUMPTION).
    discharge_efficiency: float = 0.97
    # Sand starts leaving once the plate is within this of the end of its stroke (ASSUMPTION).
    discharge_onset_m: float = 0.15
    pusher_stroke_m: float = 0.65
    zones_x: tuple = ((-4.5, -2.7), (-2.7, 2.0), (2.0, 3.5), (3.5, 4.5))   # in ZONES order
    arena_half_width: float = 2.5
    # Berm target rectangle (axis-aligned): centre and size (x extent, y extent).
    # PLACEMENT IS ASSUMED -- the organizers have not given its coordinates.
    berm_target_xy: tuple = (4.0, 0.0)
    berm_target_size: tuple = (0.9, 1.25)

    @property
    def excavation_x(self):
        return self.zones_x[2]

    @property
    def construction_x(self):
        return self.zones_x[3]

    @classmethod
    def from_params(cls, p: dict) -> 'MaterialParams':
        """From the arena_params.yaml dict (arena_layout.load_params) or the same keys flattened."""
        m, z = p['material'], p['zones']
        return cls(scoop_fill_m3=m['scoop_fill_l'] / 1000.0, container_capacity_m3=m['container_capacity_l'] / 1000.0,
                   bulk_density_kg_m3=m['bulk_density_kg_m3'], max_cut_height_m=m['max_cut_height'],
                   dig_cell_m=m['dig_cell'], max_dig_depth_m=m['max_dig_depth'],
                   discharge_efficiency=m['discharge_efficiency'], discharge_onset_m=m['discharge_onset'],
                   pusher_stroke_m=m['pusher_stroke'],
                   zones_x=tuple(tuple(z[k]) for k in ('starting_zone', 'obstacle_zone', 'excavation_zone',
                                                       'construction_zone')),
                   arena_half_width=p['arena']['width'] / 2.0, berm_target_xy=tuple(z['berm_target']),
                   berm_target_size=tuple(z['berm_target_size']))


@dataclass
class MaterialEvent:
    kind: str          # 'scoop' | 'transfer' | 'spill' | 'overflow' | 'discharge' | 'blocked' | 'conservation'
    action_id: str
    accepted: bool
    volume_m3: float
    reason: str
    t: float = 0.0
    lip: tuple = ()    # scoop: bucket lip; discharge: drop point (x, y)
    detail: dict = field(default_factory=dict)

    def as_dict(self):
        return {'kind': self.kind, 'id': self.action_id, 'accepted': self.accepted,
                'volume_l': round(self.volume_m3 * 1000.0, 4), 'reason': self.reason, 't': round(self.t, 1),
                'lip': [round(v, 3) for v in self.lip], **self.detail}


class MaterialModel:

    EPS = 1e-9          # m^3 (1 mm^3): smaller moves are not booked

    def __init__(self, params: MaterialParams = MaterialParams()):
        self.p = params
        self.reset()

    def reset(self):
        self.collected_m3 = 0.0
        self.in_bucket_m3 = 0.0
        self.in_container_m3 = 0.0
        self.deposited_in_target_m3 = 0.0
        self.deposited_outside_target_m3 = 0.0
        self.spilled_m3 = {}            # zone name ('robot' = overflow on the rover) -> m^3
        self.transferred_m3 = 0.0       # total bucket -> container
        self.removed_by_site = {}       # (i, j) cell -> m^3 already dug
        self.events = []
        self._credited_ids = set()
        self._discharge = None          # {'id', 'base', 'out'} while a discharge is open

    # ----------------------------------------------------------------- geometry

    def zone_of(self, x: float, y: float) -> str:
        if abs(y) > self.p.arena_half_width:
            return 'outside'
        for name, (a, b) in zip(ZONES, self.p.zones_x):
            if a <= x <= b:
                return name
        return 'outside'

    def site_of(self, x: float, y: float) -> tuple:
        c = self.p.dig_cell_m
        return (math.floor(x / c), math.floor(y / c))

    def site_capacity_m3(self) -> float:
        return self.p.dig_cell_m ** 2 * self.p.max_dig_depth_m

    def site_remaining_m3(self, x: float, y: float) -> float:
        return max(0.0, self.site_capacity_m3() - self.removed_by_site.get(self.site_of(x, y), 0.0))

    def in_excavation_zone(self, x: float, y: float) -> bool:
        return self.zone_of(x, y) == 'excavation'

    def in_construction_zone(self, x: float, y: float) -> bool:
        return self.zone_of(x, y) == 'construction'

    def target_margin(self, x: float, y: float) -> float:
        """Distance (m) from (x, y) inward to the nearest berm-target edge (< 0: outside)."""
        (tx, ty), (sx, sy) = self.p.berm_target_xy, self.p.berm_target_size
        return min(sx / 2 - abs(x - tx), sy / 2 - abs(y - ty))

    def in_berm_target(self, x: float, y: float) -> bool:
        return self.target_margin(x, y) >= 0.0

    @property
    def container_room_m3(self) -> float:
        return max(0.0, self.p.container_capacity_m3 - self.in_container_m3)

    @property
    def spilled_total_m3(self) -> float:
        return sum(self.spilled_m3.values())

    def conservation_error(self) -> float:
        held = (self.in_bucket_m3 + self.in_container_m3 + self.deposited_in_target_m3
                + self.deposited_outside_target_m3 + self.spilled_total_m3)
        return self.collected_m3 - held

    # ------------------------------------------------------------------ actions

    def _record(self, ev: MaterialEvent) -> MaterialEvent:
        self.events.append(ev)
        if ev.accepted:
            self._credited_ids.add((ev.kind, ev.action_id))
        err = self.conservation_error()
        quantities = (self.collected_m3, self.in_bucket_m3, self.in_container_m3, self.deposited_in_target_m3,
                      self.deposited_outside_target_m3, *self.spilled_m3.values())
        if abs(err) > 1e-12 or min(quantities) < -1e-12:
            self.events.append(MaterialEvent('conservation', ev.action_id, False, err,
                                             f'CONSERVATION VIOLATED after {ev.kind}: error {err * 1e3:.6f} L'))
        return ev

    def _book(self, ev: MaterialEvent) -> MaterialEvent:
        """Record ev, merged into the previous event when it continues it (same kind, id and
        reason): per-tick increments of one transfer/spill/discharge become one event; a
        discharge keeps the volume-weighted mean drop point."""
        last = self.events[-1] if self.events else None
        if last is not None and (last.kind, last.action_id, last.reason, last.accepted) == \
                (ev.kind, ev.action_id, ev.reason, ev.accepted) and ev.kind in ('transfer', 'spill', 'overflow',
                                                                                'discharge'):
            v0, v1 = last.volume_m3, ev.volume_m3
            if ev.lip and last.lip and v0 + v1 > 0:
                last.lip = tuple((a * v0 + b * v1) / (v0 + v1) for a, b in zip(last.lip, ev.lip))
            last.volume_m3 = v0 + v1
            last.t = ev.t
            last.detail.update(ev.detail)
            self.events.pop()
            return self._record(last)
        return self._record(ev)

    def _spill(self, vol: float, zone: str):
        self.spilled_m3[zone] = self.spilled_m3.get(zone, 0.0) + vol

    def scoop(self, action_id: str, lip: tuple, pose_reached: bool, hold_capacity_m3: float,
              t: float = 0.0) -> MaterialEvent:
        """One dig pass. lip = bucket-lip (x, y, z) in the arena frame at the CUT pose;
        hold_capacity_m3 = what the bucket holds at the MEASURED curl pose."""
        x, y, z = lip

        def reject(reason):
            return self._record(MaterialEvent('scoop', action_id, False, 0.0, reason, t, tuple(lip)))
        if ('scoop', action_id) in self._credited_ids:
            return reject('duplicate action id (already credited)')
        if not pose_reached:
            return reject('dig pose not reached')
        if not self.in_excavation_zone(x, y):
            return reject(f'bucket lip at ({x:.2f}, {y:.2f}) is outside the excavation zone')
        if z > self.p.max_cut_height_m:
            return reject(f'bucket lip {z:.3f} m above the sand (max {self.p.max_cut_height_m} m)')
        room = hold_capacity_m3 - self.in_bucket_m3
        if room <= self.EPS:
            return reject(f'bucket holds only {hold_capacity_m3 * 1e3:.3f} L at the measured curl pose '
                          f'and already has {self.in_bucket_m3 * 1e3:.3f} L')
        available = self.site_remaining_m3(x, y)
        if available <= self.EPS:
            return reject(f'dig site {self.site_of(x, y)} is exhausted')
        vol = min(self.p.scoop_fill_m3, room, available)
        site = self.site_of(x, y)
        self.removed_by_site[site] = self.removed_by_site.get(site, 0.0) + vol
        self.in_bucket_m3 += vol
        self.collected_m3 += vol
        return self._record(MaterialEvent('scoop', action_id, True, vol, 'collected', t, tuple(lip), {
            'site': list(site), 'site_left_l': round(self.site_remaining_m3(x, y) * 1000, 3),
            'hold_l': round(hold_capacity_m3 * 1000, 3)}))

    def bucket_update(self, action_id: str, hold_capacity_m3: float, releases_into_container: bool,
                      zone: str, t: float = 0.0) -> dict:
        """Sand beyond what the bucket holds at its MEASURED pose leaves it now.
        Returns {'transferred', 'overflow', 'spilled'} (m^3) moved by this call."""
        moved = {'transferred': 0.0, 'overflow': 0.0, 'spilled': 0.0}
        excess = self.in_bucket_m3 - max(0.0, hold_capacity_m3)
        if excess <= self.EPS:
            return moved
        self.in_bucket_m3 -= excess
        if releases_into_container:
            into = min(excess, self.container_room_m3)
            over = excess - into
            self.in_container_m3 += into
            self.transferred_m3 += into
            if over > 0.0:
                self._spill(over, 'robot')
            moved['transferred'], moved['overflow'] = into, over
            # all books updated before any event is recorded (each record checks conservation)
            if into > self.EPS:
                self._book(MaterialEvent('transfer', action_id, True, into, 'bucket -> container', t))
            if over > self.EPS:
                self._book(MaterialEvent('overflow', action_id, True, over,
                                         'container full: overflow spilled on/around the rover', t))
        else:
            self._spill(excess, zone)
            moved['spilled'] = excess
            self._book(MaterialEvent('spill', action_id, True, excess,
                                     f'bucket cannot hold its load at the measured pose: spilled in {zone}', t,
                                     detail={'zone': zone}))
        return moved

    def discharge_start(self, action_id: str, t: float = 0.0) -> bool:
        """Open a discharge: the container's load now is what the plate stroke acts on."""
        if self._discharge is not None:
            return False
        self._discharge = {'id': action_id, 'base': self.in_container_m3, 'out': 0.0, 'blocked': False}
        return True

    def discharge_update(self, gate_open: bool, plate_travel_m: float, drop_xy: tuple, t: float = 0.0) -> float:
        """Book what the MEASURED plate travel has pushed out since the last call. Nothing
        leaves through a gate not measured open. Returns m^3 discharged by this call."""
        d = self._discharge
        if d is None:
            return 0.0
        p = self.p
        onset = p.pusher_stroke_m - p.discharge_onset_m
        frac = min(1.0, max(0.0, (plate_travel_m - onset) / p.discharge_onset_m))
        due = d['base'] * p.discharge_efficiency * frac - d['out']
        due = min(due, self.in_container_m3)
        if due <= self.EPS:
            return 0.0
        if not gate_open:
            if not d['blocked']:
                d['blocked'] = True
                self._record(MaterialEvent('blocked', d['id'], False, 0.0,
                                           'plate pushing against a gate not measured open: nothing discharged', t))
            return 0.0
        x, y = drop_xy
        self.in_container_m3 -= due
        d['out'] += due
        if self.in_berm_target(x, y):
            self.deposited_in_target_m3 += due
            where = 'in berm target'
        elif self.in_construction_zone(x, y):
            self.deposited_outside_target_m3 += due
            where = 'in the construction zone, OUTSIDE the berm target'
        else:
            zone = self.zone_of(x, y)
            self._spill(due, zone)
            where = f'OUTSIDE the construction zone (spilled in {zone})'
        self._book(MaterialEvent('discharge', d['id'], True, due, where, t, (x, y),
                                 {'in_target': where == 'in berm target', 'plate_m': round(plate_travel_m, 3),
                                  'target_margin_m': round(self.target_margin(x, y), 3)}))
        return due

    def discharge_end(self) -> dict:
        """Close the discharge; returns {'base', 'out', 'residue'} in m^3."""
        d, self._discharge = self._discharge, None
        if d is None:
            return {'base': 0.0, 'out': 0.0, 'residue': self.in_container_m3}
        return {'base': d['base'], 'out': d['out'], 'residue': self.in_container_m3}

    # ------------------------------------------------------------------ summary

    def summary(self) -> dict:
        rho = self.p.bulk_density_kg_m3
        acc = [e for e in self.events if e.accepted]
        l3 = lambda v: round(v * 1000, 4)    # noqa: E731
        return {
            'note': 'SIMULATED ESTIMATE from geometry and assumed parameters; no sand moves in Gazebo',
            'collected_l': l3(self.collected_m3),
            'in_bucket_l': l3(self.in_bucket_m3),
            'in_container_l': l3(self.in_container_m3),
            'transferred_l': l3(self.transferred_m3),
            'deposited_in_target_l': l3(self.deposited_in_target_m3),
            'deposited_outside_target_l': l3(self.deposited_outside_target_m3),
            'spilled_l': {k: l3(v) for k, v in sorted(self.spilled_m3.items())},
            'spilled_total_l': l3(self.spilled_total_m3),
            'deposited_in_target_cm3': round(self.deposited_in_target_m3 * 1e6, 1),
            'collected_kg': round(self.collected_m3 * rho, 3),
            'conservation_error_l': self.conservation_error() * 1000,
            'conservation_ok': not any(e.kind == 'conservation' for e in self.events),
            'scoops_ok': sum(e.kind == 'scoop' for e in acc),
            'discharges': len({e.action_id for e in acc if e.kind == 'discharge'}),
            'rejected': sum(not e.accepted for e in self.events),
            'events': [e.as_dict() for e in self.events],
        }


def bcp_mass(berm_volume_cm3: float, run_time_min: float, robot_mass_kg: float) -> float:
    """Rulebook "Construction Berm Productivity - Normalized for Robot Mass":
    berm volume within the target zone (cm^3) / (run time in minutes * robot mass in kg).
    Fed with simulated volumes this is an ESTIMATE, not a score."""
    if run_time_min <= 0 or robot_mass_kg <= 0:
        raise ValueError('run time and robot mass must be positive')
    return berm_volume_cm3 / (run_time_min * robot_mass_kg)


def pile_shape(volume_m3: float, repose_deg: float = 34.0) -> tuple:
    """(radius, height) of a conical sand pile of the given volume for the Gazebo visual:
    a cone at the angle of repose (ASSUMED 34 deg, loose dry sand). The visual has no
    collision and is hidden from the LiDAR (material_visualizer.py); it is a picture
    of the accounted volume only."""
    if volume_m3 <= 0:
        return 0.0, 0.0
    t = math.tan(math.radians(repose_deg))
    r = (3.0 * volume_m3 / (math.pi * t)) ** (1.0 / 3.0)
    return r, r * t
