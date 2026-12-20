# Cobot Studio — 6-DOF Nova Cobot Simulator

Interactive browser-based 6-DOF collaborative robot (Nova 2 / Nova 5) simulator modeled after **DobotStudio Pro**, with 3D digital twin rendering, inverse kinematics, surface-stop collision detection, DobotStudio Pro 4.1 Lua scripting, visual Blockly programming, and stereoscopic VR 3D mode.

## Features
- **Nova 2 & Nova 5 Models:** `±180°` joint limits (`J1–J6`), 6-DOF forward & damped least-squares inverse kinematics.
- **DobotStudio Pro Interface:** Jog panel (`Joint` / `Base Cartesian`, continuous & step modes), Point List (`+ Obtain` points), Drag-to-Teach in 3D, and live coordinate strip.
- **Dual Programming:** Visual **Blockly** (`Motion`, `I/O & Tool`, `Control` with `Repeat` loops) and **Script** editor/uploader supporting **DobotStudio Pro 4.1 Lua (`scr0.lua`)**, Python SDK, G-Code, JSON, CSV, and simple DSL.
- **3D Collision & HRC Safety:** Real-time worktable, self-collision, and virtual obstacle contact detection that stops the cobot flush at the surface.
- **VR & Offline Ready:** Stereoscopic Side-by-Side **VR 3D** mode (`64 mm` IPD) and standalone single-file `dobot-studio-nova-offline.html`.
