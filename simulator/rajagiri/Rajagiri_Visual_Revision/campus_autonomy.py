"""Follow the gate–bus bay–Auditorium loop mission in the Rajagiri simulator."""

import random
from math import radians
from heapq import heappop, heappush
from math import atan2, ceil, degrees, hypot, sqrt

import carla

from generate_satellite_campus import xy
from validate_map import number


def lane_route(roads, edges, start, finish):
    queue = [(0, start, [start])]
    visited = set()
    while queue:
        cost, lane, path = heappop(queue)
        if lane == finish:
            return path
        if lane in visited:
            continue
        visited.add(lane)
        for successor in edges[lane]:
            heappush(queue, (cost + number(roads[successor[0]], "length"),
                             successor, path + [successor]))
    raise ValueError(f"No directed lane route from {start} to {finish}")


def lane_points(carla_map, roads, route, start_s, end_s):
    for i, (road, lane) in enumerate(route):
        length = number(roads[road], "length")
        first, last = (0.08, length - 0.08) if lane > 0 else (length - 0.08, 0.08)
        first = start_s if i == 0 else first
        last = end_s if i == len(route)-1 else last
        steps = max(1, ceil(abs(last-first)/0.3))
        for k in range(steps+1):
            wp = carla_map.get_waypoint_xodr(road,lane,first+(last-first)*k/steps)
            yield wp.transform.location


def bay_point(x, y):
    p = xy((x,y))
    return carla.Location(p.real,-p.imag,0)


def curve(a,b,c,d):
    steps = max(2,ceil((a.distance(b)+b.distance(c)+c.distance(d))/0.28))
    for k in range(1,steps+1):
        t = k/steps
        yield a*((1-t)**3)+b*(3*t*(1-t)**2)+c*(3*t*t*(1-t))+d*(t**3)


def mission_lanes(roads, edges):
    outbound = lane_route(roads, edges, (3,-1), (25,1))
    inbound = [(25,1)]
    for waypoint in ((30,1),(32,1),(29,1),(35,-1),(3,1)):
        inbound.extend(lane_route(roads,edges,inbound[-1],waypoint)[1:])
    return outbound, inbound


def mission_paths(carla_map, roads, edges):
    outbound, inbound = mission_lanes(roads, edges)
    entrance_length = number(roads[3],"length")
    approach = list(lane_points(carla_map,roads,outbound,entrance_length/2,29))
    back = list(lane_points(carla_map,roads,inbound,53,entrance_length-1.1))
    entry = carla_map.get_waypoint_xodr(25,1,29).transform
    exit_pose = carla_map.get_waypoint_xodr(25,1,53).transform
    park = bay_point(1609,557)
    bend = bay_point(1570,533)
    approach.extend(curve(approach[-1],approach[-1]+entry.get_forward_vector()*6,
                          bay_point(1548,534),bend))
    approach.extend(curve(bend,bay_point(1590,532),bay_point(1609,541),park))
    leave = bay_point(1575,582)
    departure = [park,*curve(park,bay_point(1609,578),bay_point(1593,587),leave)]
    merge = bay_point(1514,548)
    departure.extend(curve(leave,bay_point(1556,577),bay_point(1534,543),merge))
    departure.extend(curve(merge,bay_point(1498,552),
                           back[0]-exit_pose.get_forward_vector()*4,back[0]))
    return approach, departure+back[1:]


def heading(a,b):
    return degrees(atan2(b.y-a.y,b.x-a.x))


def error_angle(target, actual):
    return (target-actual+180)%360-180


def speed_profile(path):
    limits = [60/3.6] * len(path)
    limits[-1] = .55
    for i in range(len(path)-2,-1,-1):
        a,b,c = path[max(0,i-8)],path[i],path[min(len(path)-1,i+8)]
        span = (a.distance(b)+b.distance(c))/2
        if min(a.distance(b), b.distance(c)) > .1:
            bend = abs(radians(error_angle(heading(b,c),heading(a,b))))
            limits[i] = min(limits[i],sqrt(2.4*span/max(.001,bend)))
        limits[i] = min(limits[i],sqrt(limits[i+1]**2 + 5*b.distance(path[i+1])))
    return limits


class CampusMission:
    """Track one route stage at a time and hold the car at each destination."""

    def __init__(self, paths):
        self.paths = paths
        self.limits = speed_profile(paths[0])
        self.leg = self.index = 0
        self.parked_at = None
        self.obstacle_range = 0.0
        self.status = "To bus bay"

    def rejoin(self, pose, network=None):
        path = self.paths[self.leg]
        p = carla.Location(pose.location.x, pose.location.y, 0)
        if self.parked_at is not None and p.distance(path[-1]) < .8:
            return True
        nearby = [i for i in range(len(path)-1)
                  if p.distance(path[i]) < 2.1 and
                  abs(error_angle(heading(path[i],path[i+1]),pose.rotation.yaw)) < 75]
        if nearby:
            self.index = min(nearby, key=lambda i:p.distance(path[i]))
        elif network:
            cmap, roads, edges = network
            wp = cmap.get_waypoint(p)
            if (not wp or wp.transform.location.distance(p) > wp.lane_width/2 + .8
                    or abs(error_angle(wp.transform.rotation.yaw, pose.rotation.yaw)) > 85):
                return False
            transition = []
            outer = cmap.get_waypoint_xodr(wp.road_id,2,wp.s) if wp.lane_id == 1 else None
            if outer is not None:
                for step in range(41):
                    outer = cmap.get_waypoint_xodr(wp.road_id,2,wp.s)
                    fraction = step/40
                    blend = fraction**2 * (3-2*fraction)
                    transition.append(wp.transform.location*(1-blend) + outer.transform.location*blend)
                    if step < 40:
                        options = [w for w in wp.next(.3) if w.lane_id == 1]
                        if not options:
                            return False
                        wp = options[0]
                wp = outer
            source = (wp.road_id, wp.lane_id)
            # Connect to a forward point on the current mission using legal lane links.
            joins = sorted(range(0,len(path)-1,10), key=lambda i:p.distance(path[i]))
            for i in joins:
                dest = cmap.get_waypoint(path[i])
                if not dest or dest.transform.location.distance(path[i]) > .6:
                    continue
                target = (dest.road_id,dest.lane_id)
                if target == source and (dest.s-wp.s)*wp.lane_id < 0:
                    continue
                try:
                    route = lane_route(roads,edges,source,target)
                except (ValueError,KeyError):
                    continue
                prefix = list(lane_points(cmap,roads,route,wp.s,dest.s))
                self.paths = list(self.paths)
                self.paths[self.leg] = transition + prefix + path[i+1:]
                self.index = 0
                break
            else:
                return False
        else:
            return False
        self.parked_at = None
        self.obstacle_range = 0
        self.status = "Returning via Auditorium loop" if self.leg else "To bus bay"
        self.limits = speed_profile(self.paths[self.leg])
        return True

    def indicators(self, speed, waiting_for_crossing):
        lights = carla.VehicleLightState
        if waiting_for_crossing:
            return lights.LeftBlinker | lights.RightBlinker
        if self.status in ("Parked", "At main gate", "Off route", "Obstacle detected"):
            return 0
        path = self.paths[self.leg]
        ahead = min(len(path)-1, self.index + max(15, round((4+speed*.65)/.28)))
        if ahead <= self.index + 2:
            return 0
        current_heading = heading(path[self.index], path[self.index+2])
        upcoming_heading = heading(path[ahead-2], path[ahead])
        turn = error_angle(upcoming_heading, current_heading)
        if abs(turn) < 23:
            return 0
        return lights.RightBlinker if turn > 0 else lights.LeftBlinker

    def control(self, pose, speed, now, speed_limit=float("inf")):
        stop = carla.VehicleControl(brake=1)
        if self.status in ("At main gate","Off route"):
            return stop
        if self.status == "Obstacle detected":
            self.status = "Returning via Auditorium loop" if self.leg else "To bus bay"
        if self.parked_at is not None:
            if now-self.parked_at < 4:
                return stop
            if not self.leg:
                self.leg, self.index, self.parked_at = 1, 0, None
                self.status = "Returning via Auditorium loop"
                self.limits = speed_profile(self.paths[1])
        path = self.paths[self.leg]
        p = carla.Location(pose.location.x,pose.location.y,0)
        window = range(max(0,self.index-2),min(len(path),self.index+18))
        self.index = max(self.index,min(window,key=lambda i:p.distance(path[i])))
        if p.distance(path[self.index]) > 2.2:
            self.status = "Off route"
            return stop
        remaining = (len(path)-1-self.index)*0.28
        end_gap = p.distance(path[-1])
        if remaining < 1.4 and end_gap < .7:
            if speed < .22:
                if self.leg:
                    self.status = "At main gate"
                else:
                    self.status = "Parked"
                    self.parked_at = now
            return stop
        target = min(len(path)-1,self.index+1)
        while target < len(path)-1 and p.distance(path[target]) < max(2.8,speed*.55):
            target += 1
        angle = error_angle(heading(p,path[target]),pose.rotation.yaw)
        steer = max(-.8,min(.8,angle/34))
        speed_target = min(self.limits[self.index],max(.55,sqrt(1.7*max(remaining,end_gap if remaining<2 else 0))))
        diff = min(speed_target,speed_limit)-speed
        if speed_limit != float("inf") and speed_limit < .1:
            return carla.VehicleControl(steer=steer, brake=max(.3,min(1,speed*.45)))
        return carla.VehicleControl(steer=steer,throttle=max(0,min(.9,.13+.26*diff)),
                                    brake=max(0,min(1,-.5*(diff+.12))))

    def lead_vehicle(self, vehicle, pose, candidates):
        path = self.paths[self.leg]
        nearest = None
        for actor in candidates:
            p = actor.get_location()
            if pose.location.distance(p) > 46:
                continue
            distance = 0
            best_error = 1.65
            for i in range(self.index,min(len(path)-1,self.index+170)):
                start,end = path[i:i+2]
                step = end-start
                length = step.length()
                if length < .001:
                    continue
                along = max(0,min(length,((p.x-start.x)*step.x+(p.y-start.y)*step.y)/length))
                error = p.distance(start+step*(along/length))
                if error < best_error and distance+along > 1:
                    yaw = heading(start,end)
                    if abs(error_angle(actor.get_transform().rotation.yaw,yaw)) < 38:
                        best_error = error
                        gap = distance+along-actor.bounding_box.extent.x-vehicle.bounding_box.extent.x
                        speed = actor.get_velocity().length()
                        match = actor,p,gap,speed
                distance += length
            if best_error < 1.65 and (nearest is None or match[2] < nearest[2]):
                nearest = match
        return nearest

    def tick(self, vehicle, world, now, traffic=()):
        pose = vehicle.get_transform()
        speed = vehicle.get_velocity().length()
        lead = self.lead_vehicle(vehicle,pose,traffic)
        limit = float("inf")
        if lead:
            _,_,gap,lead_speed = lead
            # Match the leader at a two-second gap, with room to brake if it stops.
            desired_gap = 3.0 + 2.0*lead_speed
            limit = max(0,min(lead_speed+.55*(gap-desired_gap),
                              sqrt(max(0,lead_speed**2+5*(gap-3)))))
        control = self.control(pose,speed,now,limit)
        if lead and limit < self.limits[self.index] and self.status not in ("Parked","At main gate","Off route"):
            self.status = "Following traffic"
        elif self.status == "Following traffic":
            self.status = "Returning via Auditorium loop" if self.leg else "To bus bay"
        if control.throttle > 0:
            # A short forward clearance check guards the scripted route when
            # a vehicle or scenery is in the lane immediately ahead.
            box = vehicle.bounding_box
            front = box.location.x + box.extent.x
            # Keep checking the original stopping distance as the car slows.
            clearance = max(self.obstacle_range, 1.0 + speed*0.55)
            distance = front + clearance
            for side in (-.85,0,.85):
                start = pose.transform(carla.Location(x=front+.1,y=side,z=.85))
                end = pose.transform(carla.Location(x=distance,y=side,z=.85))
                hits = world.cast_ray(start,end)
                if lead and lead[2] > 2.0:
                    actor,location,_,_ = lead
                    hits = [hit for hit in hits
                            if hit.label != carla.CityObjectLabel.Car
                            or hit.location.distance(location) > actor.bounding_box.extent.length()+.3]
                if hits:
                    self.obstacle_range = clearance
                    self.status = "Obstacle detected"
                    control = carla.VehicleControl(brake=1,steer=control.steer)
                    break
            else:
                self.obstacle_range = 0.0
        vehicle.apply_control(control)

class CampusCrossings:
    """Run campus traffic and stage pedestrian crossings."""

    def __init__(self, network):
        self.map, self.roads, edges = network
        outbound,inbound = mission_lanes(self.roads,edges)
        ring = {(road,2) for road in range(20,24)}
        allowed = set(outbound[1:]+inbound[:-1]) | ring
        # Keep the directed roundabout movements so traffic can return to the first exit.
        allowed.update(connector for lane in ring for connector in edges[lane] if edges[connector] & ring)
        self.roaming_lanes = allowed
        while True:
            dead_ends = {lane for lane in self.roaming_lanes if not edges[lane] & self.roaming_lanes}
            if not dead_ends:
                break
            self.roaming_lanes.difference_update(dead_ends)
        self.actor = None
        self.next_time = 3
        self.traffic = []
        zones = ((4,), (24,25), (25,26), (29,30,32), (29,30,32), (20,21), (22,23))
        self.spawn_slots = [sorted(lane for lane in self.roaming_lanes if lane[0] in roads)
                            for roads in zones]
        self.next_spawn = 0

    def drive_traffic(self, world, player, now):
        if self.spawn_slots and now >= self.next_spawn:
            self.next_spawn = now + .5
            road, lane = random.choice(self.spawn_slots[0])
            length = number(self.roads[road],"length")
            wp = self.map.get_waypoint_xodr(road,lane,length*random.uniform(.25,.75))
            positions = [player.get_location(), *(car.get_location() for car,_,_ in self.traffic)]
            if wp and all(wp.transform.location.distance(p) > 10 for p in positions):
                pose = wp.transform
                pose.location.z += .35
                bp = world.get_blueprint_library().find("vehicle.tesla.model3")
                bp.set_attribute("role_name","rajagiri_campus_traffic")
                if bp.has_attribute("color"):
                    bp.set_attribute("color",random.choice(bp.get_attribute("color").recommended_values))
                car = world.try_spawn_actor(bp,pose)
                if car is not None:
                    self.traffic.append((car,wp,random.uniform(3.0,4.0)))
                    self.spawn_slots.pop(0)
            else:
                self.spawn_slots.append(self.spawn_slots.pop(0))

        player_position = player.get_location()
        traffic_positions = {car.id:car.get_location() for car,_,_ in self.traffic}
        pedestrian = [self.actor.get_location()] if self.actor is not None else []
        for i,(car,wp,target_speed) in enumerate(self.traffic):
            pose = car.get_transform()
            if pose.location.distance(wp.transform.location) < 3.6:
                choices = [w for w in wp.next(2) if (w.road_id,w.lane_id) in self.roaming_lanes]
                if choices:
                    wp = random.choice(choices)
                    self.traffic[i] = car,wp,target_speed

            angle = error_angle(heading(pose.location,wp.transform.location),pose.rotation.yaw)
            turn_speed = min(target_speed, max(1.8,4.2-abs(angle)*.06))
            forward = pose.get_forward_vector()
            speed = car.get_velocity().length()
            blocked = False
            others = [player_position, *pedestrian,
                      *(p for actor_id,p in traffic_positions.items() if actor_id != car.id)]
            for other in others:
                delta = other-pose.location
                ahead = delta.x*forward.x+delta.y*forward.y
                lateral = abs(delta.y*forward.x-delta.x*forward.y)
                if 0 < ahead < 5.5 + speed*.6 and lateral < 2.1:
                    blocked = True
                    break
            car.apply_control(carla.VehicleControl(
                steer=max(-.8,min(.8,angle/32)),
                throttle=0 if blocked else max(0,min(.45,.18+.3*(turn_speed-speed))),
                brake=1 if blocked else max(0,min(1,(speed-turn_speed-.3)*.4))))

    def close(self):
        for car,_,_ in self.traffic:
            car.destroy()
        self.traffic.clear()
        if self.actor is not None:
            self.actor.destroy()
            self.actor = None

    def update(self, world, vehicle, mission, now, enabled):
        self.drive_traffic(world, vehicle, now)
        if self.actor is None:
            if (not enabled or now < self.next_time or mission.parked_at is not None
                    or mission.status in ("Off route", "At main gate")):
                return False
            path = mission.paths[mission.leg]
            i = mission.index
            ahead = max(12, vehicle.get_velocity().length()**2/8 + 9)
            j = i
            while j+1 < len(path) and path[j].distance(path[i]) < ahead:
                j += 1
            if j+10 >= len(path) or abs(error_angle(heading(path[j],path[j+8]),
                                                     heading(path[i],path[j]))) > 12:
                return False
            self.center = path[j]
            yaw = heading(path[j],path[j+8]) + random.choice((-90,90))
            self.rotation = carla.Rotation(yaw=yaw)
            self.direction = self.rotation.get_forward_vector()
            self.height = .95
            self.start = self.center - self.direction*5 + carla.Location(z=self.height)
            catalog = world.get_blueprint_library()
            bp = random.choice(catalog.filter("walker.pedestrian.*"))
            self.actor = world.try_spawn_actor(bp,carla.Transform(self.start,self.rotation))
            self.next_time = now + 2
            if self.actor is None:
                return False
            self.actor.set_simulate_physics(False)
            self.started = now
        travel = (now-self.started)*1.35
        if travel >= 12:
            self.actor.destroy()
            self.actor = None
            self.next_time = now + random.uniform(16,29)
            return False
        self.actor.set_transform(carla.Transform(self.start+self.direction*travel,self.rotation))
        return travel < 7 and vehicle.get_location().distance(self.center) < 48

