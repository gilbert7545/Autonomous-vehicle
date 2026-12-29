"""Render strips that follow the authored lane widths, tapers and curves."""
from math import ceil
from pathlib import Path
import struct
import xml.etree.ElementTree as ET
from validate_map import default_map_path, geometry_at, lane_cross_section, number


def uses_matte_paint(road):
    return int(road.get("id")) in (3,20,21,22,23) or 1000 <= int(road.get("junction")) <= 1003


def panels():
    for road in ET.parse(default_map_path()).getroot().findall("road"):
        road_id = int(road.get("id"))
        surface = "VisPave" if road_id in (4,34) else "VisTarr"
        for geometry in road.findall("./planView/geometry"):
            length = number(geometry,"length")
            curvature = max(abs(geometry_at(geometry, i/12)[2]) for i in range(13))
            step = min(10, (.32/max(curvature,.0001))**.5)
            widths = road.findall("./lanes/laneSection/*/lane/width")
            if any(number(w,"c") or number(w,"d") for w in widths):
                step = min(step, 2)
            count = ceil(length / step)
            previous = None
            for i in range(count+1):
                fraction = i/count
                station = number(geometry,"s") + fraction*length
                p,t,_ = geometry_at(geometry,fraction)
                lanes = lane_cross_section(road,station).values()
                low = min(o-w/2 for o,w in lanes)
                high = max(o+w/2 for o,w in lanes)
                section = p+1j*t*low, p+1j*t*high
                if previous:
                    yield surface,(previous[0],section[0],section[1],previous[1])
                previous = section
        if not uses_matte_paint(road):
            continue
        from road_markings import road_lines
        for color, thickness, vertices in road_lines(road):
            for a,b in zip(vertices,vertices[1:]):
                steps=max(1,ceil(abs(b-a)/5))
                normal=1j*(b-a)/max(.00001,abs(b-a))*thickness/2
                for j in range(steps):
                    p=a+(b-a)*j/steps
                    q=a+(b-a)*(j+1)/steps
                    yield ("VisMark" if color=="white" else "VisEdge"),(p-normal,q-normal,q+normal,p+normal)


def road_meshes():
    for idx,(surface,corners) in enumerate(panels()):
        yield ("rajagiri_visual_pavement","/Game/RajagiriVisual/DrivePanels/P%d/SM_Ap_Roof.SM_Ap_Roof"%idx,
               sum(corners)/4,{"VisPave":.020,"VisTarr":.014,"VisEdge":.033,"VisMark":.033}[surface],1,0)


def build_panels(content):
    root = Path(content)/"RajagiriVisual"
    marker = struct.pack("<4I",12,4,12,4)
    templates = {}
    for surface in ("VisTarr","VisPave","VisMark","VisEdge"):
        source=root/surface/"SM_Ap_Roof"
        payload=source.with_suffix(".uexp").read_bytes()
        templates[surface]=(source.with_suffix(".uasset").read_bytes(),payload,
                            [i+16 for i in range(len(payload)) if payload.startswith(marker,i)])
    for idx,(surface,corners) in enumerate(panels()):
        header,payload,buffers = templates[surface]
        center=sum(corners)/4
        data=bytearray(payload)
        # CARLA culls each panel using the bounds baked into its cooked mesh.
        bounds = data.index(struct.pack("<2f",200,200) + struct.pack("<f",1.7325348380836658e-05) + struct.pack("<f",282.84271240234375)) - 12
        extent_x = max(abs((p-center).real) for p in corners)*100+.1
        extent_y = max(abs((p-center).imag) for p in corners)*100+.1
        struct.pack_into("<7f",data,bounds,0,0,0,extent_x,extent_y,1,(extent_x**2+extent_y**2+1)**.5)
        length=abs(corners[1]-corners[0])/4
        width=abs(corners[3]-corners[0])/4
        for start in buffers:
            for k,(p,uv) in enumerate(zip(corners,((0,width),(length,width),(length,0),(0,0)))):
                d=p-center
                struct.pack_into("<3f",data,start+12*k,100*d.real,-100*d.imag,0)
                struct.pack_into("<2e",data,start+114+8*k,*uv)
        path=root/"DrivePanels"/f"P{idx}"/"SM_Ap_Roof"
        path.parent.mkdir(parents=True,exist_ok=True)
        path.with_suffix(".uasset").write_bytes(header)
        path.with_suffix(".uexp").write_bytes(data)

