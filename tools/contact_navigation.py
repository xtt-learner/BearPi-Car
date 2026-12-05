"""Target-specific final contact, with all other obstacles kept intact."""
import copy
import math
from collections import Counter
import numpy as np


def target_contact_cells(grid, points):
    origin,u,v,up=[np.asarray(grid[k],float) for k in ('origin','basis_u','basis_v','up')]
    scale,cell=grid['cm_per_scene_unit'],grid['cell_cm']
    counts=Counter()
    for point in np.asarray(points,float):
        delta=point-origin
        if not .5 <= delta@up*scale <= 20:continue
        col,row=np.floor(np.array([delta@u,delta@v])*scale/cell).astype(int)
        counts[(int(row),int(col))]+=1
    # A cell containing even one non-target point is never exempted.
    return [[row,col] for row,col,total in grid.get('obstacle_cell_counts',[])
            if total>0 and counts[(row,col)]==total]


def plan_contact_route(grid,start,front,approach_stop,target,cells,gap_cm=2.,overlap_cm=1.,direction=None):
    from auto_navigation_geometry import plan_grid_route
    from vehicle_footprint import rectangle_motion_clear
    if grid.get('vehicle',{}).get('shape')!='rectangle':return None
    if not all(math.isfinite(x) and x>=0 for x in (gap_cm,overlap_cm)):return None
    start,front,approach,target=[np.asarray(p,float) for p in (start,front,approach_stop,target)]
    up=np.asarray(grid['up'],float);scale=grid['cm_per_scene_unit']
    route=plan_grid_route(grid,start,front,approach)
    if route is None:
        if np.linalg.norm(start-approach)*scale>.05:return None
        route=dict(geometry=dict(start=start.tolist(),front=front.tolist(),up=up.tolist()),legs=[],waypoints=[start.tolist()])
    previous=(np.asarray(route['waypoints'][-1])-np.asarray(route['waypoints'][-2])) if len(route['waypoints'])>1 else front-start
    previous/=np.linalg.norm(previous)
    heading=np.asarray(direction,float) if direction is not None else previous
    heading-=heading@up*up
    if np.linalg.norm(heading)<1e-9:return None
    heading/=np.linalg.norm(heading)
    origin,u,v=[np.asarray(grid[k],float) for k in ('origin','basis_u','basis_v')]
    project=lambda p:np.array([(p-origin)@u,(p-origin)@v])*scale
    old=math.atan2(previous@v,previous@u);new=math.atan2(heading@v,heading@u)
    # Any required final alignment happens while the cup is still an obstacle.
    if not rectangle_motion_clear(grid,project(approach),old,new,project(approach)):return None
    contact_grid=dict(grid)
    occupied=np.asarray(grid['occupied'],bool).copy()
    for row,col in cells:
        if not (0<=row<occupied.shape[0] and 0<=col<occupied.shape[1]):return None
        occupied[row,col]=False
    contact_grid['occupied']=occupied.tolist()
    distance=gap_cm+overlap_cm
    end=approach+heading*distance/scale
    if not rectangle_motion_clear(contact_grid,project(approach),new,new,project(end)):return None
    route=copy.deepcopy(route)
    turn=math.degrees((new-old+math.pi)%(2*math.pi)-math.pi)
    if abs(turn)<1e-6:turn=0.
    if route['legs'] and not turn:route['legs'][-1]['distance_cm']+=distance
    else:route['legs'].append(dict(turn_deg=turn,distance_cm=distance))
    route['waypoints'].append(end.tolist())
    route['geometry'].update(target=target.tolist(),stop=end.tolist())
    route.update(turn_deg=route['legs'][0]['turn_deg'],distance_cm=sum(l['distance_cm'] for l in route['legs']),
                 contact_target=True,contact_overlap_cm=overlap_cm,contact_direction=heading.tolist(),
                 approach_stop=approach.tolist(),contact_point=(approach+heading*gap_cm/scale).tolist(),
                 planner='rectangle_contact_motion')
    return route
