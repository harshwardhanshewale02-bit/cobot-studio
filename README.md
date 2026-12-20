![Cobot Studio — 6-DOF Nova Cobot Simulator](poster.jpg)

# Cobot Studio — 6-DOF Nova Cobot Simulator

**Live 24/7 Simulator:** https://harshwardhanshewale02-bit.github.io/cobot-studio/  
**Standalone Offline Bundle:** [`dobot-studio-nova-offline.html`](https://harshwardhanshewale02-bit.github.io/cobot-studio/dobot-studio-nova-offline.html)

Interactive browser-based 6-DOF collaborative robot (Nova 2 / Nova 5) simulator modeled after **DobotStudio Pro**, with 3D digital twin rendering, inverse kinematics, surface-stop collision detection, DobotStudio Pro 4.1 Lua scripting, visual Blockly programming, and stereoscopic VR 3D mode.

## Features
- **Nova 2 & Nova 5 Models:** `±180°` joint limits (`J1–J6`), 6-DOF forward & damped least-squares inverse kinematics.
- **DobotStudio Pro Interface:** Jog panel (`Joint` / `Base Cartesian`, continuous & step modes), Point List (`+ Obtain` points), Drag-to-Teach in 3D, and live coordinate strip.
- **Dual Programming:** Visual **Blockly** (`Motion`, `I/O & Tool`, `Control` with `Repeat` loops) and **Script** editor/uploader supporting **DobotStudio Pro 4.1 Lua (`scr0.lua`)**, Python SDK, G-Code, JSON, CSV, and simple DSL.
- **3D Collision & HRC Safety:** Real-time worktable, self-collision, and virtual obstacle contact detection that stops the cobot flush at the surface.
- **VR & Offline Ready:** Stereoscopic Side-by-Side **VR 3D** mode (`64 mm` IPD) and single-file offline HTML download (`⬇ Offline App`).

## Project Files
- `index.html` — Main Cobot Studio UI
- `styles.css` — DobotStudio Pro theme & Blockly layout
- `kinematics.js` — 6-DOF forward/inverse kinematics & 3D collision detection
- `renderer.js` — 3D Nova cobot renderer & Stereoscopic VR 3D mode
- `script-runner.js` — DobotStudio Pro 4.1 Lua, Python, G-Code, JSON, CSV & DSL runner
- `blockly-studio.js` — Visual Blockly workspace & Lua code generator
- `app.js` — Simulation loop, Drag-to-Teach, Point List & HRC safety
- `dobot-studio-nova-offline.html` — Single-file offline bundle
