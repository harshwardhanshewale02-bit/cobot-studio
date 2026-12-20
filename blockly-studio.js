(function (global) {
  "use strict";

  let uidCounter = 1;
  function nextId() {
    return "blk_" + (uidCounter++);
  }

  /**
   * DobotStudio Pro 4.1 Blockly block definitions.
   */
  const BLOCK_DEFS = {
    home: {
      cat: "motion",
      color: "#1d6ff2",
      title: "Home",
      desc: "Move to Home pose",
      fields: [],
    },
    movj: {
      cat: "motion",
      color: "#1d6ff2",
      title: "MovJ",
      desc: "Joint move to XYZ",
      canCapture: "cartesian",
      fields: [
        { key: "x", label: "X", type: "number", def: 312 },
        { key: "y", label: "Y", type: "number", def: -225 },
        { key: "z", label: "Z", type: "number", def: 165 },
        { key: "rx", label: "Rx", type: "number", def: 180 },
        { key: "ry", label: "Ry", type: "number", def: 0 },
        { key: "rz", label: "Rz", type: "number", def: 0 },
      ],
    },
    movl: {
      cat: "motion",
      color: "#1d6ff2",
      title: "MovL",
      desc: "Linear move to XYZ",
      canCapture: "cartesian",
      fields: [
        { key: "x", label: "X", type: "number", def: 312 },
        { key: "y", label: "Y", type: "number", def: -225 },
        { key: "z", label: "Z", type: "number", def: 25 },
        { key: "rx", label: "Rx", type: "number", def: 180 },
        { key: "ry", label: "Ry", type: "number", def: 0 },
        { key: "rz", label: "Rz", type: "number", def: 0 },
      ],
    },
    jointmovj: {
      cat: "motion",
      color: "#2563eb",
      title: "JointMovJ",
      desc: "Move joints J1..J6",
      canCapture: "joint",
      fields: [
        { key: "j1", label: "J1", type: "number", def: 0 },
        { key: "j2", label: "J2", type: "number", def: -24 },
        { key: "j3", label: "J3", type: "number", def: -84 },
        { key: "j4", label: "J4", type: "number", def: 108 },
        { key: "j5", label: "J5", type: "number", def: 90 },
        { key: "j6", label: "J6", type: "number", def: 0 },
      ],
    },
    relmovl: {
      cat: "motion",
      color: "#0284c7",
      title: "RelMovL",
      desc: "Relative linear shift",
      fields: [
        { key: "dx", label: "dX", type: "number", def: 0 },
        { key: "dy", label: "dY", type: "number", def: 0 },
        { key: "dz", label: "dZ", type: "number", def: 120 },
      ],
    },
    movpoint: {
      cat: "motion",
      color: "#0ea5e9",
      title: "Move Point",
      desc: "Move to Point List item",
      fields: [
        { key: "mode", label: "Cmd", type: "select", options: ["MovJ", "MovL"], def: "MovJ" },
        { key: "point", label: "Point", type: "point", def: "P1" },
      ],
    },
    gripper: {
      cat: "io",
      color: "#059669",
      title: "DO",
      desc: "Digital Output / Gripper",
      fields: [
        { key: "idx", label: "Port", type: "number", def: 1 },
        { key: "state", label: "State", type: "select", options: ["ON", "OFF"], def: "ON" },
      ],
    },
    speed: {
      cat: "io",
      color: "#0d9488",
      title: "SpeedJ / SpeedL",
      desc: "Set speed ratio %",
      fields: [
        { key: "pct", label: "%", type: "number", def: 75 },
      ],
    },
    wait: {
      cat: "control",
      color: "#d97706",
      title: "Wait",
      desc: "Delay in milliseconds",
      fields: [
        { key: "ms", label: "ms", type: "number", def: 300 },
      ],
    },
    repeat: {
      cat: "control",
      color: "#b45309",
      title: "Repeat",
      desc: "Loop nested blocks",
      isContainer: true,
      fields: [
        { key: "count", label: "Times", type: "number", def: 2 },
      ],
    },
    log: {
      cat: "control",
      color: "#7c3aed",
      title: "Log",
      desc: "Print to console",
      fields: [
        { key: "text", label: "Msg", type: "text", def: "Step done" },
      ],
    },
  };

  function createBlock(type, overrides = {}, children = []) {
    const def = BLOCK_DEFS[type];
    if (!def) throw new Error("Unknown block type: " + type);
    const values = {};
    for (const f of def.fields) {
      values[f.key] = overrides[f.key] !== undefined ? overrides[f.key] : f.def;
    }
    return {
      id: nextId(),
      type,
      values,
      children: def.isContainer ? children : undefined,
    };
  }

  function cloneBlock(blk) {
    return createBlock(
      blk.type,
      Object.assign({}, blk.values),
      blk.children ? blk.children.map(cloneBlock) : []
    );
  }

  const TEMPLATES = {
    pick_place: () => [
      createBlock("speed", { pct: 80 }),
      createBlock("home"),
      createBlock("gripper", { idx: 1, state: "OFF" }),
      createBlock("movj", { x: 312, y: -225, z: 165, rx: 180, ry: 0, rz: 0 }),
      createBlock("movl", { x: 312, y: -225, z: 25, rx: 180, ry: 0, rz: 0 }),
      createBlock("gripper", { idx: 1, state: "ON" }),
      createBlock("wait", { ms: 250 }),
      createBlock("relmovl", { dx: 0, dy: 0, dz: 140 }),
      createBlock("movj", { x: 312, y: 225, z: 165, rx: 180, ry: 0, rz: 0 }),
      createBlock("movl", { x: 312, y: 225, z: 25, rx: 180, ry: 0, rz: 0 }),
      createBlock("gripper", { idx: 1, state: "OFF" }),
      createBlock("wait", { ms: 250 }),
      createBlock("relmovl", { dx: 0, dy: 0, dz: 140 }),
      createBlock("home"),
    ],
    square_loop: () => [
      createBlock("speed", { pct: 75 }),
      createBlock("jointmovj", { j1: 0, j2: -24, j3: -84, j4: 108, j5: 90, j6: 0 }),
      createBlock("repeat", { count: 2 }, [
        createBlock("movl", { x: 300, y: -110, z: 210, rx: 180, ry: 0, rz: 0 }),
        createBlock("movl", { x: 410, y: -110, z: 210, rx: 180, ry: 0, rz: 0 }),
        createBlock("movl", { x: 410, y: 110, z: 210, rx: 180, ry: 0, rz: 0 }),
        createBlock("movl", { x: 300, y: 110, z: 210, rx: 180, ry: 0, rz: 0 }),
      ]),
      createBlock("home"),
    ],
    joint_dance: () => [
      createBlock("speed", { pct: 70 }),
      createBlock("jointmovj", { j1: -35, j2: -30, j3: -82, j4: 112, j5: 90, j6: -35 }),
      createBlock("wait", { ms: 250 }),
      createBlock("jointmovj", { j1: 35, j2: -30, j3: -82, j4: 112, j5: 90, j6: 35 }),
      createBlock("wait", { ms: 250 }),
      createBlock("home"),
    ],
  };

  /**
   * Generate DobotStudio Pro 4.1 Lua 5.1 script (scr0.lua) from Blockly tree.
   */
  function generateLua(blocks, indent = 0) {
    const pad = "  ".repeat(indent);
    const lines = [];
    if (indent === 0) {
      lines.push("-- DobotStudio Pro 4.1 Lua (scr0.lua) generated from Blockly");
    }
    for (const b of blocks) {
      const v = b.values;
      if (b.type === "home") lines.push(`${pad}Home()`);
      else if (b.type === "movj") lines.push(`${pad}MovJ({coordinate={${v.x}, ${v.y}, ${v.z}, ${v.rx}, ${v.ry}, ${v.rz}}})`);
      else if (b.type === "movl") lines.push(`${pad}MovL({coordinate={${v.x}, ${v.y}, ${v.z}, ${v.rx}, ${v.ry}, ${v.rz}}})`);
      else if (b.type === "jointmovj") lines.push(`${pad}JointMovJ({joint={${v.j1}, ${v.j2}, ${v.j3}, ${v.j4}, ${v.j5}, ${v.j6}}})`);
      else if (b.type === "relmovl") lines.push(`${pad}RelMovL(${v.dx}, ${v.dy}, ${v.dz}, 0, 0, 0)`);
      else if (b.type === "movpoint") lines.push(`${pad}${v.mode}(${v.point})`);
      else if (b.type === "gripper") {
        const st = (v.state === "ON" || v.state === "Close") ? "ON" : "OFF";
        lines.push(`${pad}DO(${v.idx ?? 1}, ${st})`);
      }
      else if (b.type === "speed") lines.push(`${pad}SpeedJ(${v.pct})\n${pad}SpeedL(${v.pct})`);
      else if (b.type === "wait") lines.push(`${pad}Wait(${v.ms})`);
      else if (b.type === "log") lines.push(`${pad}print(${JSON.stringify(String(v.text || ""))})`);
      else if (b.type === "repeat") {
        const cnt = Math.max(1, Math.min(50, parseInt(v.count, 10) || 1));
        lines.push(`${pad}for _i = 1, ${cnt} do`);
        if (b.children && b.children.length > 0) {
          lines.push(generateLua(b.children, indent + 1));
        }
        lines.push(`${pad}end`);
      }
    }
    return lines.join("\n");
  }

  class BlocklyWorkspace {
    constructor(opts) {
      this.paletteEl = opts.paletteEl;
      this.canvasEl = opts.canvasEl;
      this.codePreviewEl = opts.codePreviewEl;
      this.getPoints = opts.getPoints || (() => []);
      this.getCurrentPose = opts.getCurrentPose || null;
      this.onChange = opts.onChange || (() => {});

      this.blocks = TEMPLATES.pick_place();
      this.activeCat = "motion";
      this.selectedContainerId = null;
      this.dragPayload = null; // { kind: "new", type } | { kind: "move", id }

      this.wireCanvasDrop();
      this.renderPalette();
      this.renderWorkspace();
    }

    wireCanvasDrop() {
      this.canvasEl.addEventListener("dragover", (e) => {
        e.preventDefault();
        this.canvasEl.classList.add("drag-active");
      });
      this.canvasEl.addEventListener("dragleave", (e) => {
        if (e.target === this.canvasEl) this.canvasEl.classList.remove("drag-active");
      });
      this.canvasEl.addEventListener("drop", (e) => {
        e.preventDefault();
        this.canvasEl.classList.remove("drag-active");
        if (!this.dragPayload) return;
        this.performDrop(null, "end");
      });
    }

    setCategory(cat) {
      this.activeCat = cat;
      this.renderPalette();
    }

    loadTemplate(name) {
      if (TEMPLATES[name]) {
        this.blocks = TEMPLATES[name]();
        this.selectedContainerId = null;
        this.renderWorkspace();
      }
    }

    clear() {
      this.blocks = [];
      this.selectedContainerId = null;
      this.renderWorkspace();
    }

    addBlock(type) {
      const overrides = {};
      if (type === "movpoint") {
        const pts = this.getPoints();
        if (pts.length > 0) overrides.point = pts[0].name;
      }
      const blk = createBlock(type, overrides);
      if (this.selectedContainerId) {
        const container = this.findBlock(this.blocks, this.selectedContainerId);
        if (container && container.children) {
          container.children.push(blk);
          this.renderWorkspace();
          return;
        }
      }
      this.blocks.push(blk);
      this.renderWorkspace();
    }

    findBlock(list, id) {
      for (const b of list) {
        if (b.id === id) return b;
        if (b.children) {
          const hit = this.findBlock(b.children, id);
          if (hit) return hit;
        }
      }
      return null;
    }

    extractBlock(list, id) {
      const idx = list.findIndex((b) => b.id === id);
      if (idx >= 0) return list.splice(idx, 1)[0];
      for (const b of list) {
        if (b.children) {
          const hit = this.extractBlock(b.children, id);
          if (hit) return hit;
        }
      }
      return null;
    }

    insertNear(list, targetId, blk, position) {
      if (targetId === null) {
        list.push(blk);
        return true;
      }
      const idx = list.findIndex((b) => b.id === targetId);
      if (idx >= 0) {
        if (position === "inside" && list[idx].children) {
          list[idx].children.push(blk);
        } else {
          list.splice(position === "before" ? idx : idx + 1, 0, blk);
        }
        return true;
      }
      for (const b of list) {
        if (b.children && this.insertNear(b.children, targetId, blk, position)) return true;
      }
      return false;
    }

    isDescendant(container, targetId) {
      if (!container || !container.children) return false;
      for (const ch of container.children) {
        if (ch.id === targetId || this.isDescendant(ch, targetId)) return true;
      }
      return false;
    }

    performDrop(targetId, position) {
      const payload = this.dragPayload;
      this.dragPayload = null;
      if (!payload) return;

      let blk = null;
      if (payload.kind === "new") {
        const overrides = {};
        if (payload.type === "movpoint") {
          const pts = this.getPoints();
          if (pts.length > 0) overrides.point = pts[0].name;
        }
        blk = createBlock(payload.type, overrides);
      } else if (payload.kind === "move") {
        if (payload.id === targetId) return;
        const moving = this.findBlock(this.blocks, payload.id);
        if (moving && targetId && this.isDescendant(moving, targetId)) return;
        blk = this.extractBlock(this.blocks, payload.id);
      }
      if (!blk) return;
      this.insertNear(this.blocks, targetId, blk, position);
      this.renderWorkspace();
    }

    renderPalette() {
      this.paletteEl.innerHTML = "";
      for (const [type, def] of Object.entries(BLOCK_DEFS)) {
        if (def.cat !== this.activeCat) continue;
        const btn = document.createElement("button");
        btn.type = "button";
        btn.className = "blk-tool-btn";
        btn.draggable = true;
        btn.style.borderLeftColor = def.color;
        btn.innerHTML = `
          <span class="blk-dot" style="background:${def.color}"></span>
          <span class="blk-tool-text">
            <strong>${def.title}</strong>
            <small>${def.desc}</small>
          </span>
        `;
        btn.addEventListener("click", () => this.addBlock(type));
        btn.addEventListener("dragstart", (e) => {
          this.dragPayload = { kind: "new", type };
          if (e.dataTransfer) e.dataTransfer.effectAllowed = "copy";
        });
        this.paletteEl.appendChild(btn);
      }
    }

    renderBlockNode(blk, depth = 0) {
      const def = BLOCK_DEFS[blk.type];
      const wrap = document.createElement("div");
      wrap.className = "blk-node";
      wrap.style.setProperty("--blk-color", def.color);
      wrap.dataset.id = blk.id;
      wrap.draggable = true;

      wrap.addEventListener("dragstart", (e) => {
        if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") {
          e.preventDefault();
          return;
        }
        e.stopPropagation();
        this.dragPayload = { kind: "move", id: blk.id };
        wrap.classList.add("dragging");
        if (e.dataTransfer) e.dataTransfer.effectAllowed = "move";
      });
      wrap.addEventListener("dragend", () => {
        wrap.classList.remove("dragging");
        document.querySelectorAll(".blk-drop-before, .blk-drop-after").forEach((el) => {
          el.classList.remove("blk-drop-before", "blk-drop-after");
        });
      });
      wrap.addEventListener("dragover", (e) => {
        if (!this.dragPayload) return;
        e.preventDefault();
        e.stopPropagation();
        const rect = wrap.getBoundingClientRect();
        const isBefore = e.clientY < rect.top + rect.height * 0.5;
        wrap.classList.toggle("blk-drop-before", isBefore);
        wrap.classList.toggle("blk-drop-after", !isBefore);
      });
      wrap.addEventListener("dragleave", () => {
        wrap.classList.remove("blk-drop-before", "blk-drop-after");
      });
      wrap.addEventListener("drop", (e) => {
        if (!this.dragPayload) return;
        e.preventDefault();
        e.stopPropagation();
        const rect = wrap.getBoundingClientRect();
        const pos = e.clientY < rect.top + rect.height * 0.5 ? "before" : "after";
        wrap.classList.remove("blk-drop-before", "blk-drop-after");
        this.performDrop(blk.id, pos);
      });

      const header = document.createElement("div");
      header.className = "blk-header";

      const title = document.createElement("span");
      title.className = "blk-title";
      title.innerHTML = `<span class="blk-grip">⋮⋮</span> ${def.title}`;
      header.appendChild(title);

      const fieldsWrap = document.createElement("div");
      fieldsWrap.className = "blk-fields";
      const pts = this.getPoints();

      for (const f of def.fields) {
        const lbl = document.createElement("label");
        lbl.className = "blk-field";
        lbl.innerHTML = `<span>${f.label}</span>`;

        if (f.type === "select" || f.type === "point") {
          const sel = document.createElement("select");
          const opts = f.type === "point"
            ? (pts.length > 0 ? pts.map((p) => p.name) : [blk.values[f.key] || "P1"])
            : f.options;
          for (const opt of opts) {
            const o = document.createElement("option");
            o.value = opt;
            o.textContent = opt;
            if (blk.values[f.key] === opt) o.selected = true;
            sel.appendChild(o);
          }
          sel.addEventListener("change", () => {
            blk.values[f.key] = sel.value;
            this.updateCodePreview();
          });
          lbl.appendChild(sel);
        } else {
          const inp = document.createElement("input");
          inp.type = f.type === "number" ? "number" : "text";
          if (f.type === "number") inp.step = "any";
          inp.value = blk.values[f.key];
          inp.addEventListener("input", () => {
            blk.values[f.key] = f.type === "number" ? (parseFloat(inp.value) || 0) : inp.value;
            this.updateCodePreview();
          });
          lbl.appendChild(inp);
        }
        fieldsWrap.appendChild(lbl);
      }
      header.appendChild(fieldsWrap);

      const actions = document.createElement("div");
      actions.className = "blk-actions";
      if (def.canCapture && this.getCurrentPose) {
        const capBtn = document.createElement("button");
        capBtn.type = "button";
        capBtn.title = "Fill with current cobot pose";
        capBtn.textContent = "⌖";
        capBtn.addEventListener("click", () => {
          const pose = this.getCurrentPose();
          if (!pose) return;
          if (def.canCapture === "cartesian") {
            blk.values.x = Math.round(pose.xyz[0]);
            blk.values.y = Math.round(pose.xyz[1]);
            blk.values.z = Math.round(pose.xyz[2]);
            blk.values.rx = Math.round(pose.euler[0]);
            blk.values.ry = Math.round(pose.euler[1]);
            blk.values.rz = Math.round(pose.euler[2]);
          } else if (def.canCapture === "joint") {
            for (let k = 0; k < 6; k++) blk.values[`j${k + 1}`] = Math.round(pose.joints[k] * 10) / 10;
          }
          this.renderWorkspace();
        });
        actions.appendChild(capBtn);
      }

      const dupBtn = document.createElement("button");
      dupBtn.type = "button";
      dupBtn.title = "Duplicate block";
      dupBtn.textContent = "⧉";
      dupBtn.addEventListener("click", () => {
        this.insertNear(this.blocks, blk.id, cloneBlock(blk), "after");
        this.renderWorkspace();
      });
      actions.appendChild(dupBtn);

      const delBtn = document.createElement("button");
      delBtn.type = "button";
      delBtn.title = "Delete block";
      delBtn.textContent = "✕";
      delBtn.addEventListener("click", () => {
        if (this.selectedContainerId === blk.id) this.selectedContainerId = null;
        this.extractBlock(this.blocks, blk.id);
        this.renderWorkspace();
      });
      actions.appendChild(delBtn);

      header.appendChild(actions);
      wrap.appendChild(header);

      if (def.isContainer) {
        const body = document.createElement("div");
        body.className = "blk-children" + (this.selectedContainerId === blk.id ? " targeted" : "");
        body.addEventListener("dragover", (e) => {
          if (!this.dragPayload) return;
          e.preventDefault();
          e.stopPropagation();
          body.classList.add("targeted");
        });
        body.addEventListener("dragleave", () => {
          if (this.selectedContainerId !== blk.id) body.classList.remove("targeted");
        });
        body.addEventListener("drop", (e) => {
          if (!this.dragPayload) return;
          e.preventDefault();
          e.stopPropagation();
          if (this.selectedContainerId !== blk.id) body.classList.remove("targeted");
          this.performDrop(blk.id, "inside");
        });

        const targetBar = document.createElement("div");
        targetBar.className = "blk-target-bar";
        targetBar.textContent = this.selectedContainerId === blk.id
          ? "● Adding inside loop (click to exit)"
          : "Drop blocks here or click to add inside loop";
        targetBar.addEventListener("click", () => {
          this.selectedContainerId = this.selectedContainerId === blk.id ? null : blk.id;
          this.renderWorkspace();
        });
        body.appendChild(targetBar);

        if (blk.children && blk.children.length > 0) {
          for (const ch of blk.children) {
            body.appendChild(this.renderBlockNode(ch, depth + 1));
          }
        }
        wrap.appendChild(body);
      }

      return wrap;
    }

    renderWorkspace() {
      this.canvasEl.innerHTML = "";
      if (this.blocks.length === 0) {
        this.canvasEl.innerHTML = `<div class="empty-msg">Drag blocks from the toolbox or click any block to build your DobotStudio Lua program.</div>`;
      } else {
        for (const blk of this.blocks) {
          this.canvasEl.appendChild(this.renderBlockNode(blk, 0));
        }
      }
      this.updateCodePreview();
    }

    getCode() {
      return generateLua(this.blocks, 0);
    }

    updateCodePreview() {
      const code = this.getCode();
      if (this.codePreviewEl) this.codePreviewEl.textContent = code;
      this.onChange(code);
    }
  }

  global.NovaBlockly = {
    BLOCK_DEFS,
    TEMPLATES,
    generateLua,
    BlocklyWorkspace,
  };
})(typeof window !== "undefined" ? window : globalThis);
