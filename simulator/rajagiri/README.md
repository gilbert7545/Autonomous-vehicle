# Rajagiri campus simulator

The Windows CARLA prototype models the Rajagiri campus road network and scenery. The default launcher opens the revised driving client with a live campus map. The original version remains available through the same launcher. The scripted route starts at the main gate, visits the bus bay and returns via the Auditorium loop.

## Windows setup

1. Install 64-bit Python 3.12 with the Windows `py.exe` launcher and Tkinter. Provide a [CARLA 0.9.16 Windows installation](https://github.com/carla-simulator/carla/releases/tag/0.9.16) with the matching CPython 3.12 wheel and `PythonAPI/examples/manual_control.py`. The scripts default to `C:\AVT`. If using a different installation directory, update `$carlaRoot` in both launchers.
2. From `simulator/rajagiri`, prepare the revised scenery using the loose CARLA building assets. Run this step before starting CARLA.

   ```powershell
   $carlaRoot = 'C:\AVT'
   $content = Join-Path $carlaRoot 'CarlaUE4\Content'
   py -3.12 -m venv .venv
   .\.venv\Scripts\python.exe -m pip install 'numpy<2'
   .\.venv\Scripts\python.exe .\Rajagiri_Visual_Revision\prepare_tile_material.py $content
   .\.venv\Scripts\python.exe .\Rajagiri_Visual_Revision\prepare_campus_surfaces.py $content
   .\Launch-Rajagiri.ps1
   ```

The revised launcher uses port 2100 and installs the compatible CARLA wheel and remaining Python dependencies when needed. The original launcher (`-Original`, port 2000) can be used after preparing its scenery with the asset scripts in the top-level simulator folder.

Use **W/A/S/D** or the arrow keys to drive, **Tab** to change cameras, **F6** to switch modes and **Esc** to exit.

## Checks

```powershell
.\.venv\Scripts\python.exe -B .\Rajagiri_Visual_Revision\validate_map.py
.\.venv\Scripts\python.exe -B .\Rajagiri_Visual_Revision\validate_map.py --carla
```

The packaged wide map passed static validation with 132 roads, 18 junctions, 97 movements and 9 directed loops. The CARLA 0.9.16 Python map parser traversed all 9 loops and agreed with all 163 driving-lane successor sets. The parser emitted a warning for empty georeferencing and used defaults. These results cover road topology and local waypoint traversal. The rendered driving mission and separate ROS 2 module integration require their own acceptance runs.

The existing captures in `Rajagiri_Visual_Revision/Entrance_Preview/` document the campus appearance. See the source files and test scripts for the scripted mission and CARLA waypoint verification.

## Source

This snapshot was prepared from the AVT workspace at local commit `3e68f323f9691699282577e7994336f74ef3af6a`, with subsequent workspace changes included. Local commits record Jefin Jans as author. The team repo is [gilbert7545/Autonomous-vehicle](https://github.com/gilbert7545/Autonomous-vehicle).
