"""Lightweight, live campus map using the visual build's OpenDRIVE file."""

import argparse
from math import ceil, cos, radians, sin
from pathlib import Path
import tkinter as tk
import xml.etree.ElementTree as ET

import carla

from campus_buildings import BUILDINGS
from generate_satellite_campus import xy
from validate_map import geometry_at, lane_cross_section, number


def build_map(path):
    surfaces = []
    for road in ET.parse(path).getroot().findall("road"):
        for geometry in road.findall("./planView/geometry"):
            length = number(geometry, "length")
            steps = ceil(length / 2)
            near, far = [], []
            for step in range(steps + 1):
                fraction = step / steps
                point, tangent, _ = geometry_at(geometry, fraction)
                lanes = lane_cross_section(road, number(geometry, "s") + fraction * length).values()
                near.append(point + 1j * tangent * min(offset - width/2 for offset,width in lanes))
                far.append(point + 1j * tangent * max(offset + width/2 for offset,width in lanes))
            surfaces.append((near + far[::-1], "#9d6553" if road.get("id") in ("4", "34") else "#657581"))
    return surfaces


class MapWindow:
    def __init__(self, path, port):
        self.root = tk.Tk()
        self.root.title("Rajagiri Campus Map")
        self.root.geometry("550x460+26+90")
        self.root.minsize(420, 340)
        self.root.configure(bg="#17232c")
        tk.Label(self.root, text="Rajagiri Campus", font=("Segoe UI", 16, "bold"),
                 bg="#17232c", fg="white", anchor="w", padx=15).pack(fill="x", pady=(8, 0))
        self.status = tk.Label(self.root, text="", font=("Segoe UI", 10),
                               bg="#17232c", fg="#c6d3dc", anchor="w", padx=15)
        self.status.pack(fill="x", pady=(0, 7))
        self.canvas = tk.Canvas(self.root, bg="#253a35", highlightthickness=0)
        self.canvas.pack(expand=True, fill="both")
        self.surfaces = build_map(path)
        corners = [p for outline,_ in self.surfaces for p in outline]
        self.center = complex((min(p.real for p in corners)+max(p.real for p in corners))/2,
                              (min(p.imag for p in corners)+max(p.imag for p in corners))/2)
        self.span = (max(p.real for p in corners)-min(p.real for p in corners),
                     max(p.imag for p in corners)-min(p.imag for p in corners))
        client = carla.Client("127.0.0.1", port)
        client.set_timeout(2)
        self.world = client.get_world()
        self.vehicles = []
        self.refresh_roster = 0
        self.canvas.bind("<Configure>", self.draw_roads)
        self.refresh()

    def screen(self, point):
        width,height = self.canvas.winfo_width(),self.canvas.winfo_height()
        scale = max(.1,min((width-32)/self.span[0],(height-42)/self.span[1]))
        offset = (point-self.center)*scale
        return width/2+offset.real,height/2-offset.imag

    def polygon(self, points, **kwargs):
        self.canvas.create_polygon(*(value for p in points for value in self.screen(p)), **kwargs)

    def draw_roads(self, event=None):
        self.canvas.delete("layout")
        for building in BUILDINGS:
            self.polygon(map(xy,building.outline),fill="#c3aaa0",tags="layout")
        for outline,color in self.surfaces:
            self.polygon(outline,fill=color,tags="layout")
        for point,label in ((5+65j,"Main gate"), (2-2j,"Roundabout"),
                            (198-65j,"Bus bay"), (128-149j,"Auditorium")):
            self.canvas.create_text(*self.screen(point),text=label,fill="white",
                                    font=("Segoe UI",10,"bold"), tags="layout")
        self.canvas.create_text(15,13,text="N ↑",anchor="nw",fill="#e2ebe4",tags="layout")
        self.canvas.tag_lower("layout")

    def refresh(self):
        self.canvas.delete("vehicles")
        try:
            if self.refresh_roster == 0:
                self.vehicles = [(a,a.attributes.get("role_name")) for a in
                                 self.world.get_actors().filter("vehicle.*")]
            self.refresh_roster = (self.refresh_roster+1)%16
            snapshot = self.world.get_snapshot()
            count = 0
            for actor, role in self.vehicles:
                is_charger = role == "rajagiri_manual_driver"
                if not is_charger and role != "rajagiri_campus_traffic":
                    continue
                state = snapshot.find(actor.id)
                if state is None:
                    continue
                pose = state.get_transform()
                x,y = self.screen(complex(pose.location.x,-pose.location.y))
                angle = radians(pose.rotation.yaw)
                forward, side = (cos(angle),sin(angle)), (-sin(angle),cos(angle))
                size,color = (10,"#65ddff") if is_charger else (6,"#ffbd6b")
                self.canvas.create_polygon(
                    x+forward[0]*size,y+forward[1]*size,
                    x-forward[0]*size/2+side[0]*size/2,y-forward[1]*size/2+side[1]*size/2,
                    x-forward[0]*size/2-side[0]*size/2,y-forward[1]*size/2-side[1]*size/2,
                    fill=color,outline="#11202a",tags="vehicles")
                count += not is_charger
            self.status.configure(text=f"Blue  Charger     •     Amber  Traffic ({count})")
        except RuntimeError:
            self.status.configure(text="Waiting for the simulator")
            self.refresh_roster = 0
        self.root.after(250,self.refresh)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--map",type=Path,required=True)
    parser.add_argument("--port",type=int,required=True)
    args = parser.parse_args()
    MapWindow(args.map,args.port).root.mainloop()
