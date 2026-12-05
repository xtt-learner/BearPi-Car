"""Heading-aware rectangle motion on observed tabletop cells; no motor I/O."""
import heapq
import math
import time
import numpy as np


def _angle(value):
    return (value + math.pi) % (2 * math.pi) - math.pi


class _Collision:
    def __init__(self, grid):
        self.cell = float(grid['cell_cm'])
        self.observed = np.asarray(grid['observed'], bool)
        self.occupied = np.asarray(grid['occupied'], bool)
        self.height, self.width = self.observed.shape
        if self.occupied.shape != self.observed.shape:
            raise ValueError('inconsistent collision layers')
        vehicle = grid['vehicle']
        self.length = float(vehicle['length_cm'])
        self.width_cm = float(vehicle['width_cm'])
        self.margin = float(vehicle.get('margin_cm', .5))
        if (not all(math.isfinite(v) and v > 0 for v in (self.cell, self.length, self.width_cm))
                or not math.isfinite(self.margin) or self.margin < 0):
            raise ValueError('invalid vehicle dimensions')

    def _intersects(self, layer, point, theta, margin):
        c, s = math.cos(theta), math.sin(theta)
        half_l, half_w = self.length / 2 + margin, self.width_cm / 2 + margin
        ex, ey = abs(c) * half_l + abs(s) * half_w, abs(s) * half_l + abs(c) * half_w
        if (point[0] - ex < 0 or point[1] - ey < 0
                or point[0] + ex > self.width * self.cell or point[1] + ey > self.height * self.cell):
            return True
        low = np.floor((point - [ex, ey]) / self.cell).astype(int)
        high = np.minimum(np.floor((point + [ex, ey]) / self.cell).astype(int), [self.width-1, self.height-1])
        rows, cols = np.nonzero(layer[low[1]:high[1]+1, low[0]:high[0]+1])
        if not len(rows): return False
        dx = (cols + low[0] + .5) * self.cell - point[0]
        dy = (rows + low[1] + .5) * self.cell - point[1]
        h = self.cell / 2
        # Separating-axis test for the chassis and each axis-aligned grid cell.
        hit = ((abs(dx) < ex + h - 1e-9) & (abs(dy) < ey + h - 1e-9)
               & (abs(dx*c + dy*s) < half_l + h*(abs(c)+abs(s)) - 1e-9)
               & (abs(-dx*s + dy*c) < half_w + h*(abs(c)+abs(s)) - 1e-9))
        return bool(hit.any())

    def clear(self, point, theta):
        # Unknown floor is never turned into free floor. Extra clearance is
        # applied to physical obstacles, rather than twice to masked shadows.
        # 0.15cm also covers the maximum between-sample displacement at the
        # chosen 0.25cm / 1deg resolution for the supported chassis dimensions.
        sampling_margin = max(.15, math.hypot(self.length,self.width_cm)/2*math.sin(math.radians(.5)))
        return (not self._intersects(~self.observed, point, theta, sampling_margin)
                and not self._intersects(self.occupied, point, theta, self.margin+sampling_margin))

    def motion(self, point, initial, final, stop):
        turn = _angle(final-initial)
        # <=1deg and <=0.25cm samples, with obstacle clearance retained.
        for theta in np.linspace(initial, initial+turn, max(2, int(abs(turn)/math.radians(1))+2)):
            if not self.clear(point, theta): return False
        distance = float(np.linalg.norm(stop-point))
        for p in np.linspace(point, stop, max(2, int(distance/min(.25, self.cell/2))+2)):
            if not self.clear(p, final): return False
        return True


def rectangle_motion_clear(grid, point_cm, initial_heading, final_heading, stop_cm):
    return _Collision(grid).motion(np.asarray(point_cm, float), initial_heading,
                                   final_heading, np.asarray(stop_cm, float))


def plan_rectangle_route(grid, start, front, stop, max_expansions=1500, search_seconds=1.):
    """Try checked short motion first, then an 8-heading local A* detour.

    Turns are checked through their sweep, not just at the start/end heading.
    Every returned leg remains a turn followed by forward travel, matching the
    existing gateway protocol. No blocked start is moved to a different cell.
    """
    try:
        collision = _Collision(grid)
        origin, u, v, up = [np.asarray(grid[k], float) for k in ('origin','basis_u','basis_v','up')]
        scale = float(grid['cm_per_scene_unit'])
        start, front, stop = [np.asarray(p, float) for p in (start,front,stop)]
        if (not np.isfinite([start, front, stop]).all() or scale <= 0
                or max(abs((np.asarray([start,stop])-origin)@up))*scale > .5): return None
        project = lambda p: np.array([(p-origin)@u, (p-origin)@v])*scale
        a, b = project(start), project(stop)
        heading = project(front)-a
        if np.linalg.norm(heading) < 1e-9 or np.linalg.norm(b-a) < .05: return None
        theta = math.atan2(heading[1],heading[0])
        if not collision.clear(a,theta): return None
        def connection(p, angle, q):
            delta=q-p
            if np.linalg.norm(delta)<1e-9: return []
            new=math.atan2(delta[1],delta[0])
            if collision.motion(p,angle,new,q): return [(p,q,new)]
            return None
        movements=connection(a,theta,b)
        if movements is None:
            if not any(collision.clear(b,k*math.pi/12) for k in range(24)):return None
            # Grid translations stay at exact continuous coordinates relative
            # to the supplied start, avoiding a hidden snap of the vehicle.
            queue=[];costs={};previous={};counter=0
            for k in {int(math.floor(theta/(math.pi/4)))%8,int(math.ceil(theta/(math.pi/4)))%8}:
                angle=k*math.pi/4
                if collision.motion(a,theta,angle,a):
                    key=(0,0,k);costs[key]=abs(_angle(angle-theta))*2
                    heapq.heappush(queue,(np.linalg.norm(b-a),counter,key));counter+=1
            goal=None;tail=None;expanded=0;steps=((1,0),(1,1),(0,1),(-1,1),(-1,0),(-1,-1),(0,-1),(1,-1))
            deadline=time.monotonic()+search_seconds
            while queue and expanded<max_expansions and time.monotonic()<deadline:
                _,_,key=heapq.heappop(queue);x,y,k=key;p=a+np.array([x,y])*collision.cell;angle=k*math.pi/4
                expanded+=1
                if np.linalg.norm(b-p)<=2.:
                    tail=connection(p,angle,b)
                    if tail is not None:goal=key;break
                dx,dy=steps[k]
                for nxt in ((x+dx,y+dy,k),(x,y,(k+1)%8),(x,y,(k-1)%8)):
                    nx,ny,nk=nxt;q=a+np.array([nx,ny])*collision.cell;new=nk*math.pi/4
                    extra=np.linalg.norm(q-p)+abs(_angle(new-angle))*2
                    cost=costs[key]+extra
                    if cost>=costs.get(nxt,math.inf) or not collision.motion(p,angle,new,q):continue
                    costs[nxt]=cost;previous[nxt]=key
                    heapq.heappush(queue,(cost+np.linalg.norm(b-q),counter,nxt));counter+=1
            if goal is None:return None
            chain=[goal]
            while chain[-1] in previous:chain.append(previous[chain[-1]])
            chain.reverse();movements=[]
            for one,two in zip(chain,chain[1:]):
                p=a+np.array(one[:2])*collision.cell;q=a+np.array(two[:2])*collision.cell
                if np.linalg.norm(q-p)>1e-9:movements.append((p,q,two[2]*math.pi/4))
            movements+=tail
        legs=[];waypoints=[start.tolist()];previous_angle=theta
        for p,q,angle in movements:
            distance=float(np.linalg.norm(q-p))
            if distance<1e-9:continue
            turn=math.degrees(_angle(angle-previous_angle))
            if abs(turn)<1e-6:turn=0.
            if not collision.motion(p,previous_angle,angle,q):return None
            world=origin+(q[0]*u+q[1]*v)/scale
            if legs and abs(turn)<1e-7:
                legs[-1]['distance_cm']+=distance;waypoints[-1]=world.tolist()
            else:
                legs.append(dict(turn_deg=turn,distance_cm=distance));waypoints.append(world.tolist())
            previous_angle=angle
        if not legs:return None
        waypoints[-1]=stop.tolist()
        return dict(turn_deg=legs[0]['turn_deg'],distance_cm=sum(l['distance_cm'] for l in legs),
                    geometry=dict(start=start.tolist(),front=front.tolist(),up=up.tolist(),
                                  target=stop.tolist(),stop=stop.tolist()),waypoints=waypoints,legs=legs,
                    planner='rectangle_swept_motion')
    except (ValueError,KeyError,TypeError,IndexError):return None
