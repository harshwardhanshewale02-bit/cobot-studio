(function (global) {
  "use strict";

  const K = global.NovaKinematics;

  const MAX_SCRIPT_OPS = 4000;
  const MAX_COMMANDS = 2000;

  /**
   * Built-in example scripts demonstrating coordinates (X,Y,Z), joints (J1..J6),
   * loops, gripper control, and multiple uploaded code formats.
   */
  const EXAMPLES = {
    python_xyz_joints: `# Dobot Nova Python SDK Example — XYZ Coordinates & Joint Moves
from dobot_api import DobotApiDashboard, DobotApiMove
import time

dashboard = DobotApiDashboard("192.168.5.1", 29999)
move = DobotApiMove("192.168.5.1", 30003)
dashboard.EnableRobot()
move.SpeedFactor(75)

# 1) Joint-space move to safe ready posture (J1..J6 in degrees)
move.JointMovJ(0, -24, -84, 108, 90, 0)

# 2) Pick cube #1 from Feeder Tray using X, Y, Z coordinates (mm)
move.MovJ(270, -225, 160, 180, 0, 0)
move.MovL(270, -225, 25, 180, 0, 0)
dashboard.ToolDO(1, 1)  # Close gripper
time.sleep(0.25)
move.MovL(270, -225, 160, 180, 0, 0)

# 3) Move across to Output Tray & place cube
move.MovJ(270, 225, 160, 180, 0, 0)
move.MovL(270, 225, 25, 180, 0, 0)
dashboard.ToolDO(1, 0)  # Open gripper
time.sleep(0.25)
move.MovL(270, 225, 160, 180, 0, 0)

# 4) Sweep a square in XYZ above the table using a loop
corners = [
    [320, -100, 220],
    [420, -100, 220],
    [420,  100, 220],
    [320,  100, 220],
    [320, -100, 220],
]
for pt in corners:
    move.MovL(pt[0], pt[1], pt[2], 180, 0, 0)

# 5) Return home by explicit joint angles
move.JointMovJ(0, -18, -76, 94, 90, 0)
print("Python XYZ + Joint sequence complete!")
`,

    python_loop_grid: `# Parametric XYZ Palletizing Loop (Python)
import math

Home()
SpeedFactor(80)

# Pick and stack / place 3 cubes using computed XYZ coordinates
for i in range(3):
    offset = (i - 1) * 65
    pick_x = 312 + offset
    pick_y = -225
    drop_x = 312 + offset
    drop_y = 225

    print(f"Transferring cube {i + 1}: ({pick_x}, {pick_y}) -> ({drop_x}, {drop_y})")
    MovJ(pick_x, pick_y, 170, 180, 0, 0)
    MovL(pick_x, pick_y, 24, 180, 0, 0)
    CloseGripper()
    Wait(220)
    MovL(pick_x, pick_y, 170, 180, 0, 0)

    MovJ(drop_x, drop_y, 170, 180, 0, 0)
    MovL(drop_x, drop_y, 24, 180, 0, 0)
    OpenGripper()
    Wait(220)
    MovL(drop_x, drop_y, 170, 180, 0, 0)

Home()
`,

    lua_dobot: `-- DobotStudio Pro 4.1 (CR / Nova) Lua Script (scr0.lua)
SpeedJ(75)
SpeedL(75)

local P_Hover = {coordinate={312, -225, 165, 180, 0, 0}}
local P_Pick  = {coordinate={312, -225, 25,  180, 0, 0}}
local P_OutHi = {coordinate={312,  225, 165, 180, 0, 0}}
local P_OutLo = {coordinate={312,  225, 25,  180, 0, 0}}
local J_Watch = {joint={15, -35, -60, 95, 90, 0}}

DO(1, OFF)
MovJ(P_Hover, {SpeedJ=80, CP=1})
MovL(P_Pick, {SpeedL=50, CP=0})
DO(1, ON)
Wait(300)
RelMovL(0, 0, 140, 0, 0, 0)
MovJ(P_OutHi, {SpeedJ=80, CP=1})
MovL(P_OutLo, {SpeedL=50, CP=0})
DO(1, OFF)
Wait(300)
RelMovL(0, 0, 140, 0, 0, 0)
JointMovJ(J_Watch)
print("DobotStudio Pro Lua routine complete!")
`,

    gcode_path: `; G-Code Cartesian XYZ Path (mm)
G21 ; millimeters
G90 ; absolute positioning
G28 ; home
G0 X300 Y-120 Z200
G1 X300 Y-120 Z110 F600
M3 ; close gripper
G4 P250
G1 X380 Y0 Z170
G1 X300 Y120 Z110
M5 ; open gripper
G4 P250
G0 X300 Y120 Z210
G28
`,

    dsl_simple: `# Simple Command DSL (XYZ & Joints)
SPEED 80
HOME
MOVJ 312 -225 160 180 0 0
MOVL 312 -225 25
GRIPPER CLOSE
WAIT 250
REL 0 0 140
MOVJ 312 225 160
MOVL 312 225 25
GRIPPER OPEN
WAIT 250
JOINT 0 -18 -76 94 90 0
`,

    json_steps: `[
  { "cmd": "speed", "value": 80 },
  { "cmd": "joint", "j": [0, -24, -84, 108, 90, 0] },
  { "cmd": "movj", "x": 312, "y": -225, "z": 160, "rx": 180, "ry": 0, "rz": 0 },
  { "cmd": "movl", "x": 312, "y": -225, "z": 25 },
  { "cmd": "gripper", "open": 0 },
  { "cmd": "wait", "ms": 250 },
  { "cmd": "movl", "x": 312, "y": -225, "z": 160 },
  { "cmd": "movj", "x": 312, "y": 225, "z": 160 },
  { "cmd": "movl", "x": 312, "y": 225, "z": 25 },
  { "cmd": "gripper", "open": 1 },
  { "cmd": "wait", "ms": 250 },
  { "cmd": "home" }
]`,
  };

  /**
   * Detect script language/format from filename and content.
   */
  function detectFormat(source, filename = "") {
    const ext = (filename.split(".").pop() || "").toLowerCase();
    if (ext === "json") return "json";
    if (ext === "csv") return "csv";
    if (ext === "gcode" || ext === "nc" || ext === "gc") return "gcode";
    if (ext === "lua") return "lua";
    if (ext === "js") return "js";
    if (ext === "py") return "python";

    const trimmed = source.trim();
    if (!trimmed) return "python";
    if (trimmed.startsWith("[") || trimmed.startsWith("{")) {
      try { JSON.parse(trimmed); return "json"; } catch (_) { /* fall through */ }
    }

    const lines = trimmed.split(/\r?\n/).map((l) => l.trim()).filter((l) => l && !l.startsWith("#") && !l.startsWith(";") && !l.startsWith("//") && !l.startsWith("--"));
    if (lines.length === 0) return "python";

    // G-Code check
    if (lines.some((l) => /^(G0|G00|G1|G01|G28|G90|G91|M3|M5)\b/i.test(l))) {
      return "gcode";
    }
    // CSV check (header x,y,z or j1,j2,j3 or comma-separated numeric rows)
    if (/^(cmd|type|x\s*,\s*y|j1\s*,\s*j2)/i.test(lines[0]) ||
        lines.every((l) => /^-?\d+(\.\d+)?(\s*,\s*-?\d+(\.\d+)?){2,5}$/.test(l))) {
      return "csv";
    }
    // Simple DSL check (commands without parentheses)
    if (lines.every((l) => /^(MOVJ|MOVL|MOVE|JOINT|JOINTMOVJ|REL|RELMOVJ|RELMOVL|GRIPPER|WAIT|SLEEP|SPEED|HOME)\b/i.test(l) && !l.includes("("))) {
      return "dsl";
    }
    // Lua check
    if (/^\s*--/m.test(source) || /\bcoordinate\s*=|\bjoint\s*=|\blocal\s+|\bthen\b|\bend\b/.test(source)) {
      return "lua";
    }
    // JS check
    if (/\b(const|let|var|function)\s+\w+/.test(source) && /\{[\s\S]*\}/.test(source) && !/\bcoordinate\s*=/.test(source)) {
      return "js";
    }
    return "python";
  }

  /**
   * Split code into statements while masking string literals and stripping comments.
   */
  function stripCommentOutsideStrings(line, commentTokens) {
    let inSingle = false;
    let inDouble = false;
    let esc = false;
    for (let i = 0; i < line.length; i++) {
      const ch = line[i];
      if (esc) { esc = false; continue; }
      if (ch === "\\" && (inSingle || inDouble)) { esc = true; continue; }
      if (ch === "'" && !inDouble) { inSingle = !inSingle; continue; }
      if (ch === '"' && !inSingle) { inDouble = !inDouble; continue; }
      if (!inSingle && !inDouble) {
        for (const tok of commentTokens) {
          if (line.startsWith(tok, i)) return line.slice(0, i);
        }
      }
    }
    return line;
  }

  /**
   * Convert Python f-strings f"..." / f'...' into JS template literals `...`
   * and convert Python keyword arguments fn(a, x=1, y=2) into fn(a, {__kw:true, x:1, y:2}).
   */
  function transformPythonExpr(expr) {
    // Tokenize strings so we only rewrite code outside strings
    let out = "";
    let i = 0;
    const n = expr.length;
    while (i < n) {
      const ch = expr[i];
      // Check f-string f"..." or f'...'
      if ((ch === "f" || ch === "F") && (expr[i + 1] === '"' || expr[i + 1] === "'") &&
          (i === 0 || !/[A-Za-z0-9_]/.test(expr[i - 1]))) {
        const quote = expr[i + 1];
        i += 2;
        let body = "";
        while (i < n && expr[i] !== quote) {
          if (expr[i] === "\\" && i + 1 < n) {
            body += expr[i] + expr[i + 1];
            i += 2;
          } else if (expr[i] === "{") {
            if (expr[i + 1] === "{") { body += "{"; i += 2; continue; }
            let depth = 1;
            let inner = "";
            i++;
            while (i < n && depth > 0) {
              if (expr[i] === "{") depth++;
              else if (expr[i] === "}") depth--;
              if (depth > 0) inner += expr[i];
              i++;
            }
            // Strip optional Python format spec `:...`
            const colonIdx = inner.indexOf(":");
            const cleanInner = colonIdx >= 0 ? inner.slice(0, colonIdx) : inner;
            body += "${" + transformPythonExpr(cleanInner) + "}";
          } else {
            body += expr[i] === "`" ? "\\`" : expr[i];
            i++;
          }
        }
        i++; // skip closing quote
        out += "`" + body + "`";
        continue;
      }

      // Regular string literal
      if (ch === '"' || ch === "'") {
        const quote = ch;
        let s = ch;
        i++;
        while (i < n) {
          s += expr[i];
          if (expr[i] === "\\" && i + 1 < n) {
            s += expr[i + 1];
            i += 2;
            continue;
          }
          if (expr[i] === quote) { i++; break; }
          i++;
        }
        out += s;
        continue;
      }

      // Slice syntax e.g. arr[a:b] -> handled lightly, or keywords
      if (/[A-Za-z_]/.test(ch)) {
        let j = i;
        while (j < n && /[A-Za-z0-9_]/.test(expr[j])) j++;
        const word = expr.slice(i, j);
        if (word === "True") out += "true";
        else if (word === "False") out += "false";
        else if (word === "None") out += "null";
        else if (word === "and") out += "&&";
        else if (word === "or") out += "||";
        else if (word === "not") out += "!";
        else out += word;
        i = j;
        continue;
      }

      // Floor division // -> Math.trunc fallback (handled simply via `/` if needed? Let's keep `/` for numeric)
      if (ch === "/" && expr[i + 1] === "/") {
        out += "/";
        i += 2;
        continue;
      }

      out += ch;
      i++;
    }

    // Rewrite keyword args inside function calls: fn(a, x=1, y=2) -> fn(a, {__kw:true, x:1, y:2})
    out = rewriteKeywordArgs(out);
    // Rewrite simple Python slice outside strings: ident[a:b] -> ident.slice(a, b)
    out = rewriteSlicesOutsideStrings(out);
    return out;
  }

  function rewriteSlicesOutsideStrings(code) {
    let out = "";
    let i = 0;
    while (i < code.length) {
      const ch = code[i];
      if (ch === "'" || ch === '"' || ch === "`") {
        let s = ch;
        i++;
        while (i < code.length) {
          s += code[i];
          if (code[i] === "\\" && i + 1 < code.length) { s += code[i + 1]; i += 2; continue; }
          if (code[i] === ch) { i++; break; }
          i++;
        }
        out += s;
        continue;
      }
      const sliceM = code.slice(i).match(/^([A-Za-z_]\w*)\[([^:\[\]"'`]*):([^:\[\]"'`]*)\]/);
      if (sliceM && (i === 0 || !/[A-Za-z0-9_.]/.test(code[i - 1]))) {
        const start = sliceM[2].trim() || "0";
        const end = sliceM[3].trim() ? `, ${sliceM[3].trim()}` : "";
        out += `${sliceM[1]}.slice(${start}${end})`;
        i += sliceM[0].length;
        continue;
      }
      out += ch;
      i++;
    }
    return out;
  }

  function splitTopLevelCommas(str) {
    const parts = [];
    let cur = "";
    let depth = 0;
    let inS = false, inD = false, inB = false, esc = false;
    for (let i = 0; i < str.length; i++) {
      const c = str[i];
      if (esc) { cur += c; esc = false; continue; }
      if (c === "\\" && (inS || inD || inB)) { cur += c; esc = true; continue; }
      if (c === "'" && !inD && !inB) inS = !inS;
      else if (c === '"' && !inS && !inB) inD = !inD;
      else if (c === "`" && !inS && !inD) inB = !inB;
      else if (!inS && !inD && !inB) {
        if (c === "(" || c === "[" || c === "{") depth++;
        else if (c === ")" || c === "]" || c === "}") depth--;
        else if (c === "," && depth === 0) {
          parts.push(cur.trim());
          cur = "";
          continue;
        }
      }
      cur += c;
    }
    if (cur.trim()) parts.push(cur.trim());
    return parts;
  }

  function rewriteKeywordArgs(code) {
    // Find identifier(...) calls and convert top-level `key=val` arguments into {__kw:true, ...}
    let out = "";
    let i = 0;
    let inS = false, inD = false, inB = false, esc = false;
    while (i < code.length) {
      const c = code[i];
      if (esc) { out += c; esc = false; i++; continue; }
      if (c === "\\" && (inS || inD || inB)) { out += c; esc = true; i++; continue; }
      if (c === "'" && !inD && !inB) inS = !inS;
      else if (c === '"' && !inS && !inB) inD = !inD;
      else if (c === "`" && !inS && !inD) inB = !inB;

      if (!inS && !inD && !inB && /[A-Za-z_]/.test(c)) {
        let j = i;
        while (j < code.length && /[A-Za-z0-9_.]/.test(code[j])) j++;
        const ident = code.slice(i, j);
        // Check if immediately followed by '(' and NOT a JS keyword
        if (code[j] === "(" && !/^(if|for|while|function|return|typeof|new)$/.test(ident)) {
          let depth = 1;
          let k = j + 1;
          let s2 = false, d2 = false, b2 = false, e2 = false;
          while (k < code.length && depth > 0) {
            const ch = code[k];
            if (e2) { e2 = false; k++; continue; }
            if (ch === "\\" && (s2 || d2 || b2)) { e2 = true; k++; continue; }
            if (ch === "'" && !d2 && !b2) s2 = !s2;
            else if (ch === '"' && !s2 && !b2) d2 = !d2;
            else if (ch === "`" && !s2 && !d2) b2 = !b2;
            else if (!s2 && !d2 && !b2) {
              if (ch === "(") depth++;
              else if (ch === ")") depth--;
            }
            k++;
          }
          if (depth === 0) {
            const rawArgs = code.slice(j + 1, k - 1);
            const args = splitTopLevelCommas(rawArgs);
            const posArgs = [];
            const kwPairs = [];
            for (const arg of args) {
              const m = arg.match(/^([A-Za-z_]\w*)\s*=(?!=)\s*([\s\S]+)$/);
              if (m) {
                kwPairs.push(`${m[1]}: ${rewriteKeywordArgs(m[2])}`);
              } else {
                posArgs.push(rewriteKeywordArgs(arg));
              }
            }
            if (kwPairs.length > 0) {
              posArgs.push(`{ __kw: true, ${kwPairs.join(", ")} }`);
            }
            out += `${ident}(${posArgs.join(", ")})`;
            i = k;
            continue;
          }
        }
        out += ident;
        i = j;
        continue;
      }
      out += c;
      i++;
    }
    return out;
  }

  /**
   * Transpile Python subset into JS with line tracking and loop guards.
   */
  function transpilePythonToJS(source) {
    // Strip triple-quoted strings (docstrings) preserving line count
    const cleaned = source.replace(/("""[\s\S]*?"""|'''[\s\S]*?''')/g, (m) => {
      const nl = (m.match(/\n/g) || []).length;
      return "null" + "\n".repeat(nl);
    });

    const rawLines = cleaned.split(/\r?\n/);
    // Join continuation lines where parens/brackets/braces are open
    const logicalLines = [];
    let acc = "";
    let accLine = 1;
    let depth = 0;
    for (let idx = 0; idx < rawLines.length; idx++) {
      const noComment = stripCommentOutsideStrings(rawLines[idx], ["#"]);
      const expanded = noComment.replace(/\t/g, "    ");
      if (depth === 0) {
        acc = expanded;
        accLine = idx + 1;
      } else {
        acc += " " + expanded.trim();
      }
      // Count bracket depth outside strings
      let inS = false, inD = false, esc = false;
      for (let c of expanded) {
        if (esc) { esc = false; continue; }
        if (c === "\\" && (inS || inD)) { esc = true; continue; }
        if (c === "'" && !inD) inS = !inS;
        else if (c === '"' && !inS) inD = !inD;
        else if (!inS && !inD) {
          if (c === "(" || c === "[" || c === "{") depth++;
          else if (c === ")" || c === "]" || c === "}") depth = Math.max(0, depth - 1);
        }
      }
      if (depth === 0) {
        if (acc.trim()) logicalLines.push({ line: accLine, raw: acc });
        acc = "";
      }
    }
    if (acc.trim()) logicalLines.push({ line: accLine, raw: acc });

    const out = [];
    const indentStack = [{ indent: 0, isFunc: false }];
    const scopeVars = [new Set()];
    let pendingFuncBlock = false;

    function currentDeclared() {
      return scopeVars[scopeVars.length - 1];
    }

    function closeBlocksTo(targetIndent) {
      while (indentStack.length > 1 && targetIndent < indentStack[indentStack.length - 1].indent) {
        const popped = indentStack.pop();
        out.push("}");
        if (popped.isFunc && scopeVars.length > 1) {
          scopeVars.pop();
        }
      }
      if (targetIndent !== indentStack[indentStack.length - 1].indent) {
        throw new Error("Indentation mismatch");
      }
    }

    for (const item of logicalLines) {
      const indent = item.raw.match(/^ */)[0].length;
      const text = item.raw.trim();
      if (!text) continue;

      if (indent < indentStack[indentStack.length - 1].indent) {
        try {
          closeBlocksTo(indent);
        } catch (err) {
          throw new Error(`Line ${item.line}: ${err.message}`);
        }
      } else if (indent > indentStack[indentStack.length - 1].indent) {
        indentStack.push({ indent, isFunc: pendingFuncBlock });
        pendingFuncBlock = false;
      }

      // Skip Python import/pass statements cleanly
      if (/^(import\s+|from\s+\S+\s+import\s+|pass\b)/.test(text)) {
        continue;
      }

      out.push(`__line(${item.line});`);

      // Block headers
      if (text.endsWith(":")) {
        const header = text.slice(0, -1).trim();
        let m;
        if ((m = header.match(/^def\s+([A-Za-z_]\w*)\s*\(([^)]*)\)$/))) {
          const fnName = m[1];
          const params = m[2].split(",").map((p) => p.trim().split("=")[0].trim()).filter(Boolean);
          currentDeclared().add(fnName);
          const fnScope = new Set(params);
          scopeVars.push(fnScope);
          pendingFuncBlock = true;
          out.push(`function ${fnName}(${m[2]}) {`);
          continue;
        }
        if ((m = header.match(/^if\s+([\s\S]+)$/))) {
          out.push(`if (${transformPythonExpr(m[1])}) {`);
          continue;
        }
        if ((m = header.match(/^elif\s+([\s\S]+)$/))) {
          out.push(`else if (${transformPythonExpr(m[1])}) {`);
          continue;
        }
        if (header === "else") {
          out.push(`else {`);
          continue;
        }
        if ((m = header.match(/^while\s+([\s\S]+)$/))) {
          out.push(`while (__guard(${item.line}) && (${transformPythonExpr(m[1])})) {`);
          continue;
        }
        if ((m = header.match(/^for\s+([A-Za-z_]\w*(?:\s*,\s*[A-Za-z_]\w*)*)\s+in\s+([\s\S]+)$/))) {
          const lhs = m[1].trim();
          const iterExpr = transformPythonExpr(m[2].trim());
          const vars = lhs.split(",").map((v) => v.trim());
          vars.forEach((v) => currentDeclared().add(v));
          const target = vars.length > 1 ? `[${vars.join(", ")}]` : vars[0];
          out.push(`for (const ${target} of ${iterExpr}) { __guard(${item.line});`);
          continue;
        }
      }

      // Return statement
      if (text === "return" || text.startsWith("return ")) {
        const rhs = text.slice(6).trim();
        out.push(rhs ? `return ${transformPythonExpr(rhs)};` : "return;");
        continue;
      }
      if (text === "break" || text === "continue") {
        out.push(`${text};`);
        continue;
      }

      // Assignment: a, b = ... or a = ... (avoid ==, +=, -=, *=, /=)
      const assignM = text.match(/^([A-Za-z_]\w*(?:\s*,\s*[A-Za-z_]\w*)*)\s*=(?!=)\s*([\s\S]+)$/);
      if (assignM) {
        const lhs = assignM[1].trim();
        let rhs = transformPythonExpr(assignM[2].trim());
        if (lhs.includes(",")) {
          const vars = lhs.split(",").map((v) => v.trim());
          const rhsParts = splitTopLevelCommas(rhs);
          if (rhsParts.length > 1) rhs = `[${rhsParts.join(", ")}]`;
          const allNew = vars.every((v) => !currentDeclared().has(v));
          vars.forEach((v) => currentDeclared().add(v));
          out.push(`${allNew ? "let " : ""}[${vars.join(", ")}] = ${rhs};`);
        } else {
          const decl = !currentDeclared().has(lhs);
          currentDeclared().add(lhs);
          out.push(`${decl ? "let " : ""}${lhs} = ${rhs};`);
        }
        continue;
      }

      // Augmented assignment or expression statement
      out.push(`${transformPythonExpr(text)};`);
    }

    while (indentStack.length > 1) {
      indentStack.pop();
      out.push("}");
    }
    return out.join("\n");
  }

  /**
   * Convert Lua `{ ... }` table literals into JS `[...]` arrays or `{...}` objects.
   */
  function convertLuaTables(src) {
    let out = "";
    let i = 0;
    while (i < src.length) {
      if (src[i] === '"' || src[i] === "'") {
        const q = src[i];
        out += q;
        i++;
        while (i < src.length) {
          out += src[i];
          if (src[i] === "\\" && i + 1 < src.length) { out += src[i + 1]; i += 2; continue; }
          if (src[i] === q) { i++; break; }
          i++;
        }
        continue;
      }
      if (src[i] === "{") {
        let depth = 1;
        let k = i + 1;
        let inS = false, inD = false, esc = false;
        while (k < src.length && depth > 0) {
          const ch = src[k];
          if (esc) { esc = false; k++; continue; }
          if (ch === "\\" && (inS || inD)) { esc = true; k++; continue; }
          if (ch === "'" && !inD) inS = !inS;
          else if (ch === '"' && !inS) inD = !inD;
          else if (!inS && !inD) {
            if (ch === "{") depth++;
            else if (ch === "}") depth--;
          }
          k++;
        }
        const inner = src.slice(i + 1, k - 1).trim();
        const parts = splitTopLevelCommas(inner).map(convertLuaTables);
        const isDict = parts.some((p) => /^[A-Za-z_]\w*\s*=(?!=)/.test(p));
        if (isDict) {
          const fields = parts.map((p) => p.replace(/^([A-Za-z_]\w*)\s*=(?!=)\s*/, "$1: "));
          out += `{ ${fields.join(", ")} }`;
        } else {
          out += `[${parts.join(", ")}]`;
        }
        i = k;
        continue;
      }
      out += src[i];
      i++;
    }
    return out;
  }

  /**
   * Transpile Dobot Studio Lua subset into JS with line tracking.
   */
  function transpileLuaToJS(source) {
    // Strip --[[ ... ]] block comments preserving newlines
    let cleaned = source.replace(/--\[\[[\s\S]*?\]\]/g, (m) => "\n".repeat((m.match(/\n/g) || []).length));
    const lines = cleaned.split(/\r?\n/);
    const out = [];

    for (let idx = 0; idx < lines.length; idx++) {
      const lineNo = idx + 1;
      let text = stripCommentOutsideStrings(lines[idx], ["--"]).trim();
      if (!text) continue;
      text = convertLuaTables(text)
        .replace(/~=/g, "!==")
        .replace(/\band\b/g, "&&")
        .replace(/\bor\b/g, "||")
        .replace(/\bnot\s+/g, "!")
        .replace(/\bnil\b/g, "null")
        .replace(/\blocal\s+/g, "let ");

      out.push(`__line(${lineNo});`);

      let m;
      if ((m = text.match(/^for\s+([A-Za-z_]\w*)\s*=\s*([^,]+),\s*([^,]+?)(?:,\s*(.+?))?\s+do$/))) {
        const v = m[1], a = m[2], b = m[3], step = m[4] || "1";
        out.push(`for (let ${v} = ${a}; (${step}) >= 0 ? ${v} <= ${b} : ${v} >= ${b}; ${v} += (${step})) { __guard(${lineNo});`);
      } else if ((m = text.match(/^while\s+(.+)\s+do$/))) {
        out.push(`while (__guard(${lineNo}) && (${m[1]})) {`);
      } else if ((m = text.match(/^if\s+(.+)\s+then$/))) {
        out.push(`if (${m[1]}) {`);
      } else if ((m = text.match(/^elseif\s+(.+)\s+then$/))) {
        out.push(`} else if (${m[1]}) {`);
      } else if (text === "else") {
        out.push(`} else {`);
      } else if (text === "end") {
        out.push(`}`);
      } else if ((m = text.match(/^function\s+([A-Za-z_]\w*)\s*\(([^)]*)\)$/))) {
        out.push(`function ${m[1]}(${m[2]}) {`);
      } else if (text === "break") {
        out.push("break;");
      } else {
        out.push(`${text};`);
      }
    }
    return out.join("\n");
  }

  /**
   * Transpile JS with line tracking and basic loop safety.
   */
  function instrumentJS(source) {
    const lines = source.split(/\r?\n/);
    return lines
      .map((line, i) => {
        const t = line.trim();
        if (!t || t.startsWith("//") || t === "{" || t === "}") return line;
        const guarded = line.replace(/\b(while|for)\s*\(([^)]*)\)\s*\{/, "$1 ($2) { __guard(" + (i + 1) + ");");
        if (/^(else\b|\})/.test(t)) return guarded;
        return `__line(${i + 1}); ${guarded}`;
      })
      .join("\n");
  }

  /**
   * Parse G-Code, JSON, CSV, or Simple DSL directly into commands.
   */
  function compileStructured(format, source, api) {
    const lines = source.split(/\r?\n/);
    if (format === "json") {
      const data = JSON.parse(source);
      const list = Array.isArray(data) ? data : (data.commands || data.waypoints || data.steps || []);
      if (!Array.isArray(list)) throw new Error("JSON must be an array or have a commands/waypoints array.");
      list.forEach((step, idx) => {
        api.__line(idx + 1);
        if (typeof step === "string") {
          parseDslLine(step, api);
          return;
        }
        const cmd = String(step.cmd || step.type || step.action || (step.j || step.joints ? "joint" : "movl")).toLowerCase();
        if (cmd === "home") api.Home();
        else if (cmd === "wait" || cmd === "sleep") api.Wait(step.ms ?? (step.sec ? step.sec * 1000 : 300));
        else if (cmd === "speed") api.SpeedFactor(step.value ?? step.speed ?? 75);
        else if (cmd === "gripper" || cmd === "grip") {
          const v = step.state === "close" ? 0 : step.state === "open" ? 1 : (step.open ?? step.value ?? 1);
          api.Gripper(v);
        } else if (cmd === "joint" || cmd === "jointmovj") {
          const j = step.j || step.joints || [step.j1, step.j2, step.j3, step.j4, step.j5, step.j6];
          api.JointMovJ(...j);
        } else if (cmd === "relmovj") {
          api.RelMovJ(step.dx ?? step.x ?? 0, step.dy ?? step.y ?? 0, step.dz ?? step.z ?? 0, step.drx ?? 0, step.dry ?? 0, step.drz ?? 0);
        } else if (cmd === "relmovl") {
          api.RelMovL(step.dx ?? step.x ?? 0, step.dy ?? step.y ?? 0, step.dz ?? step.z ?? 0, step.drx ?? 0, step.dry ?? 0, step.drz ?? 0);
        } else if (cmd === "movj") {
          api.MovJ(step.x, step.y, step.z, step.rx, step.ry, step.rz);
        } else {
          api.MovL(step.x, step.y, step.z, step.rx, step.ry, step.rz);
        }
      });
      return;
    }

    if (format === "csv") {
      let headers = null;
      lines.forEach((raw, idx) => {
        const t = stripCommentOutsideStrings(raw, ["#", ";", "//"]).trim();
        if (!t) return;
        api.__line(idx + 1);
        const cols = t.split(",").map((c) => c.trim());
        if (!headers && cols.some((c) => /[A-Za-z]/.test(c)) && !/^(mov|joint|grip|wait|home)/i.test(cols[0])) {
          headers = cols.map((c) => c.toLowerCase());
          return;
        }
        if (/^(movj|movl|joint|gripper|wait|home)/i.test(cols[0])) {
          const cmd = cols[0].toLowerCase();
          const nums = cols.slice(1).map(Number);
          if (cmd === "home") api.Home();
          else if (cmd === "wait") api.Wait(nums[0] || 300);
          else if (cmd === "gripper") api.Gripper(cols[1].toLowerCase() === "close" ? 0 : cols[1].toLowerCase() === "open" ? 1 : Number(cols[1]));
          else if (cmd === "joint") api.JointMovJ(...nums);
          else if (cmd === "movj") api.MovJ(...nums);
          else api.MovL(...nums);
          return;
        }
        const vals = cols.map(Number);
        if (vals.some(Number.isNaN)) throw new Error(`Line ${idx + 1}: Invalid numeric CSV value.`);
        if (headers && headers.some((h) => h.startsWith("j1"))) {
          api.JointMovJ(...vals);
        } else {
          api.MovL(...vals);
        }
      });
      return;
    }

    if (format === "gcode") {
      let absolute = true;
      let scale = 1.0; // 1 for mm, 25.4 for inch
      lines.forEach((raw, idx) => {
        let line = raw.replace(/\([^)]*\)/g, "").split(";")[0].trim();
        if (!line) return;
        api.__line(idx + 1);
        const tokens = line.toUpperCase().match(/[A-Z][+-]?\d*(?:\.\d+)?/g) || [];
        const params = {};
        let gCode = null;
        let mCode = null;
        for (const tok of tokens) {
          const letter = tok[0];
          const val = parseFloat(tok.slice(1));
          if (letter === "G") gCode = Math.round(val);
          else if (letter === "M") mCode = Math.round(val);
          else if (!Number.isNaN(val)) params[letter] = val;
        }
        if (gCode === 20) { scale = 25.4; return; }
        if (gCode === 21) { scale = 1.0; return; }
        if (gCode === 90) { absolute = true; return; }
        if (gCode === 91) { absolute = false; return; }
        if (gCode === 28) { api.Home(); return; }
        if (gCode === 4) {
          const ms = params.P !== undefined ? params.P : (params.S !== undefined ? params.S * 1000 : 300);
          api.Wait(ms);
          return;
        }
        if (mCode === 3) { api.CloseGripper(); return; }
        if (mCode === 5) { api.OpenGripper(); return; }

        const hasCoord = "X" in params || "Y" in params || "Z" in params || "A" in params || "B" in params || "C" in params;
        if (hasCoord) {
          const cur = api.GetPose();
          const x = params.X !== undefined ? (absolute ? params.X * scale : cur[0] + params.X * scale) : cur[0];
          const y = params.Y !== undefined ? (absolute ? params.Y * scale : cur[1] + params.Y * scale) : cur[1];
          const z = params.Z !== undefined ? (absolute ? params.Z * scale : cur[2] + params.Z * scale) : cur[2];
          const rx = params.A !== undefined ? (absolute ? params.A : cur[3] + params.A) : cur[3];
          const ry = params.B !== undefined ? (absolute ? params.B : cur[4] + params.B) : cur[4];
          const rz = params.C !== undefined ? (absolute ? params.C : cur[5] + params.C) : cur[5];
          if (params.F !== undefined) {
            // Map rough feedrate mm/min to speed pct
            const pct = Math.max(15, Math.min(100, Math.round(params.F / 20)));
            api.SpeedFactor(pct);
          }
          if (gCode === 0) api.MovJ(x, y, z, rx, ry, rz);
          else api.MovL(x, y, z, rx, ry, rz);
        }
      });
      return;
    }

    // Simple DSL
    lines.forEach((raw, idx) => {
      const t = stripCommentOutsideStrings(raw, ["#", ";", "//", "--"]).trim();
      if (!t) return;
      api.__line(idx + 1);
      parseDslLine(t, api);
    });
  }

  function parseDslLine(line, api) {
    const parts = line.split(/[\s,]+/).filter(Boolean);
    const cmd = parts[0].toUpperCase();
    const nums = parts.slice(1).map(Number);
    if (cmd === "HOME") api.Home();
    else if (cmd === "WAIT" || cmd === "SLEEP") api.Wait(cmd === "SLEEP" && nums[0] < 30 ? nums[0] * 1000 : nums[0]);
    else if (cmd === "SPEED" || cmd === "SPEEDFACTOR") api.SpeedFactor(nums[0]);
    else if (cmd === "GRIPPER" || cmd === "GRIP") {
      const a = (parts[1] || "").toUpperCase();
      if (a === "CLOSE" || a === "CLOSED") api.CloseGripper();
      else if (a === "OPEN") api.OpenGripper();
      else api.Gripper(Number(parts[1]) > 1 ? Number(parts[1]) / 100 : Number(parts[1]));
    } else if (cmd === "JOINT" || cmd === "JOINTMOVJ" || cmd === "MOVEJ") api.JointMovJ(...nums);
    else if (cmd === "MOVJ") api.MovJ(...nums);
    else if (cmd === "MOVL" || cmd === "MOVE") api.MovL(...nums);
    else if (cmd === "REL" || cmd === "RELMOVL") api.RelMovL(...nums);
    else if (cmd === "RELMOVJ") api.RelMovJ(...nums);
    else throw new Error(`Unknown command "${parts[0]}"`);
  }

  /**
   * Compile any uploaded or edited script into an executable command list.
   * Returns { format, commands, logs, warnings, errors, previewPoints }.
   */
  function compileScript(source, options = {}) {
    const model = options.model || K.MODELS.nova2;
    const startJointsDeg = (options.startJointsDeg || model.presetsDeg.home).slice();
    const unitScaleToMm = options.units === "m" ? 1000 : 1;
    const requestedFormat = options.format && options.format !== "auto" ? options.format : detectFormat(source, options.filename);

    const commands = [];
    const logs = [];
    const warnings = [];
    const previewPoints = [];

    // Virtual robot state during compilation so RelMov*, GetPose, and orientation defaults work accurately
    let vQ = startJointsDeg.slice();
    let vFk = K.forwardKinematics(model, vQ, true);
    let vPoseMm = [...K.mat4Pos(vFk.tcp).map((v) => v * 1000), ...K.mat4ToEulerDeg(vFk.tcp)];
    previewPoints.push(K.mat4Pos(vFk.tcp));

    let curLine = 1;
    let opCount = 0;

    function checkBounds() {
      if (commands.length >= MAX_COMMANDS) {
        throw new Error(`Exceeded maximum ${MAX_COMMANDS} motion commands (infinite loop?).`);
      }
    }

    function updateVirtualFromJoints(qDeg) {
      vQ = K.clampJointsDeg(model, qDeg);
      vFk = K.forwardKinematics(model, vQ, true);
      vPoseMm = [...K.mat4Pos(vFk.tcp).map((v) => v * 1000), ...K.mat4ToEulerDeg(vFk.tcp)];
      previewPoints.push(K.mat4Pos(vFk.tcp));
    }

    function parsePoseArgs(rawArgs) {
      let arr = [];
      let kw = null;
      let moveOpts = null;
      for (const a of rawArgs) {
        if (a && typeof a === "object" && a.__kw) {
          kw = a;
        } else if (a && typeof a === "object" && Array.isArray(a.coordinate)) {
          arr = a.coordinate.slice();
        } else if (a && typeof a === "object" && Array.isArray(a.joint)) {
          arr = a.joint.slice();
        } else if (a && typeof a === "object" && ("SpeedJ" in a || "SpeedL" in a || "CP" in a || "User" in a || "Tool" in a || "AccJ" in a || "AccL" in a)) {
          moveOpts = a;
        } else if (Array.isArray(a)) {
          arr.push(...a);
        } else if (typeof a === "number") {
          arr.push(a);
        } else if (a && typeof a === "object" && ("x" in a || "y" in a || "z" in a)) {
          kw = a;
        }
      }
      if (moveOpts) {
        const sp = moveOpts.SpeedJ ?? moveOpts.SpeedL;
        if (sp !== undefined) api.SpeedFactor(sp);
      }
      if (kw) {
        if (Array.isArray(kw.coordinate)) arr = kw.coordinate.slice();
        else if (Array.isArray(kw.joint)) arr = kw.joint.slice();
        else {
          return {
            x: kw.x !== undefined ? kw.x : arr[0],
            y: kw.y !== undefined ? kw.y : arr[1],
            z: kw.z !== undefined ? kw.z : arr[2],
            rx: kw.rx !== undefined ? kw.rx : arr[3],
            ry: kw.ry !== undefined ? kw.ry : arr[4],
            rz: kw.rz !== undefined ? kw.rz : arr[5],
            arr,
          };
        }
      }
      return { x: arr[0], y: arr[1], z: arr[2], rx: arr[3], ry: arr[4], rz: arr[5], arr };
    }

    function pushCartesianMove(mode, rawArgs, isRel = false) {
      checkBounds();
      const p = parsePoseArgs(rawArgs);
      const sx = unitScaleToMm;
      let tx, ty, tz, trx, try_, trz;
      if (isRel) {
        tx = vPoseMm[0] + (Number(p.x ?? 0)) * sx;
        ty = vPoseMm[1] + (Number(p.y ?? 0)) * sx;
        tz = vPoseMm[2] + (Number(p.z ?? 0)) * sx;
        trx = vPoseMm[3] + Number(p.rx ?? 0);
        try_ = vPoseMm[4] + Number(p.ry ?? 0);
        trz = vPoseMm[5] + Number(p.rz ?? 0);
      } else {
        tx = p.x !== undefined ? Number(p.x) * sx : vPoseMm[0];
        ty = p.y !== undefined ? Number(p.y) * sx : vPoseMm[1];
        tz = p.z !== undefined ? Number(p.z) * sx : vPoseMm[2];
        trx = p.rx !== undefined ? Number(p.rx) : vPoseMm[3];
        try_ = p.ry !== undefined ? Number(p.ry) : vPoseMm[4];
        trz = p.rz !== undefined ? Number(p.rz) : vPoseMm[5];
      }
      if ([tx, ty, tz, trx, try_, trz].some((v) => !Number.isFinite(v))) {
        throw new Error(`Line ${curLine}: Invalid coordinate values in ${mode}().`);
      }

      const targetPosM = [tx / 1000, ty / 1000, tz / 1000];
      const targetEulerDeg = [trx, try_, trz];
      const ik = K.inverseKinematics(model, targetPosM, targetEulerDeg, vQ);
      if (!ik.success) {
        warnings.push(`Line ${curLine}: Target (${tx.toFixed(0)}, ${ty.toFixed(0)}, ${tz.toFixed(0)} mm) is near/beyond reach (closest ${ik.posErrMm.toFixed(1)} mm).`);
      }
      updateVirtualFromJoints(ik.qDeg);
      commands.push({
        type: mode, // "movj" | "movl"
        line: curLine,
        posM: targetPosM,
        eulerDeg: targetEulerDeg,
        qDeg: ik.qDeg.slice(),
        reachable: ik.success,
      });
    }

    function pushJointMove(rawArgs, isRel = false) {
      checkBounds();
      const p = parsePoseArgs(rawArgs);
      const vals = p.arr.length > 0 ? p.arr : [p.x, p.y, p.z, p.rx, p.ry, p.rz];
      const goal = vQ.slice();
      for (let i = 0; i < 6; i++) {
        if (vals[i] !== undefined) {
          const num = Number(vals[i]);
          if (!Number.isFinite(num)) throw new Error(`Line ${curLine}: Invalid joint J${i + 1} value.`);
          goal[i] = isRel ? goal[i] + num : num;
        }
      }
      for (let i = 0; i < 6; i++) {
        const [lo, hi] = model.limitsDeg[i];
        if (goal[i] < lo || goal[i] > hi) {
          warnings.push(`Line ${curLine}: J${i + 1}=${goal[i].toFixed(1)}° clamped to [${lo}°, ${hi}°].`);
        }
      }
      updateVirtualFromJoints(goal);
      commands.push({
        type: "joint",
        line: curLine,
        qDeg: vQ.slice(),
      });
    }

    function pushArcMove(rawArgs) {
      checkBounds();
      const flat = [];
      for (const a of rawArgs) {
        if (Array.isArray(a)) flat.push(...a);
        else if (a && typeof a === "object" && Array.isArray(a.coordinate)) flat.push(...a.coordinate);
        else if (typeof a === "number") flat.push(a);
      }
      if (flat.length < 6) throw new Error(`Line ${curLine}: Arc() needs intermediate and end XYZ coordinates.`);
      let x1, y1, z1, rx1, ry1, rz1, x2, y2, z2, rx2, ry2, rz2;
      if (flat.length >= 12) {
        [x1, y1, z1, rx1, ry1, rz1, x2, y2, z2, rx2, ry2, rz2] = flat;
      } else {
        [x1, y1, z1, x2, y2, z2] = flat;
        [rx1, ry1, rz1] = vPoseMm.slice(3);
        [rx2, ry2, rz2] = vPoseMm.slice(3);
      }
      const sx = unitScaleToMm / 1000;
      const midPosM = [x1 * sx, y1 * sx, z1 * sx];
      const endPosM = [x2 * sx, y2 * sx, z2 * sx];
      const endEuler = [rx2, ry2, rz2];
      const ik = K.inverseKinematics(model, endPosM, endEuler, vQ);
      if (!ik.success) {
        warnings.push(`Line ${curLine}: Arc endpoint near/beyond reach (${ik.posErrMm.toFixed(1)} mm).`);
      }
      previewPoints.push(midPosM);
      updateVirtualFromJoints(ik.qDeg);
      commands.push({
        type: "arc",
        line: curLine,
        midPosM,
        posM: endPosM,
        eulerDeg: endEuler,
        qDeg: ik.qDeg.slice(),
      });
    }

    const api = {
      __line(n) { curLine = n; },
      __guard(n) {
        opCount++;
        if (opCount > MAX_SCRIPT_OPS) {
          throw new Error(`Line ${n}: Loop limit exceeded (${MAX_SCRIPT_OPS} operations).`);
        }
        return true;
      },

      ON: 1,
      OFF: 0,
      MovJ: (...args) => pushCartesianMove("movj", args, false),
      MovL: (...args) => pushCartesianMove("movl", args, false),
      Move: (...args) => pushCartesianMove("movl", args, false),
      Go: (...args) => pushCartesianMove("movj", args, false),
      ServoP: (...args) => pushCartesianMove("movl", args, false),
      JointMovJ: (...args) => pushJointMove(args, false),
      MoveJ: (...args) => pushJointMove(args, false),
      ServoJ: (...args) => pushJointMove(args, false),
      SetJoints: (...args) => pushJointMove(args, false),
      RelMovJ: (...args) => pushCartesianMove("movj", args, true),
      RelMovL: (...args) => pushCartesianMove("movl", args, true),
      RelMovJUser: (...args) => pushCartesianMove("movj", args, true),
      RelMovLUser: (...args) => pushCartesianMove("movl", args, true),
      RelJointMovJ: (...args) => pushJointMove(args, true),
      Arc: (...args) => pushArcMove(args),

      Home: () => pushJointMove([model.presetsDeg.home], false),
      GoHome: () => pushJointMove([model.presetsDeg.home], false),

      Wait: (ms = 300) => {
        checkBounds();
        commands.push({ type: "wait", line: curLine, ms: Math.max(0, Number(ms) || 0) });
      },
      Sleep: (sec = 0.3) => {
        checkBounds();
        commands.push({ type: "wait", line: curLine, ms: Math.max(0, (Number(sec) || 0) * 1000) });
      },
      Sync: () => {},

      DO: (idx, status) => {
        checkBounds();
        const on = Number(status) > 0;
        if (Number(idx) === 1 || status === undefined) {
          commands.push({ type: "gripper", line: curLine, open: on ? 0.0 : 1.0 });
        } else {
          commands.push({ type: "log", line: curLine, text: `DO(${idx}, ${status})` });
        }
      },
      DOInstant: (idx, status) => api.DO(idx, status),
      ToolDO: (idx, status) => api.DO(idx, status),
      ToolDOInstant: (idx, status) => api.DO(idx, status),
      CP: () => {},
      AccJ: () => {},
      AccL: () => {},
      set_digital_output: (idx, status) => api.DO(idx, status),
      sleep: (val = 300) => {
        const n = Number(val) || 0;
        api.Wait(n >= 20 ? n : n * 1000);
      },
      logger: {
        info: (...args) => api.print("[INFO]", ...args),
        warn: (...args) => api.print("[WARN]", ...args),
        error: (...args) => api.print("[ERROR]", ...args),
      },
      Gripper: (val) => {
        checkBounds();
        let open = 1;
        if (typeof val === "string") open = /close/i.test(val) ? 0 : 1;
        else open = Number(val) > 1 ? Math.min(1, Number(val) / 100) : Math.max(0, Math.min(1, Number(val)));
        commands.push({ type: "gripper", line: curLine, open });
      },
      SetGripper: (val) => api.Gripper(val),
      OpenGripper: () => api.Gripper(1),
      CloseGripper: () => api.Gripper(0),

      SpeedFactor: (pct) => {
        checkBounds();
        commands.push({ type: "speed", line: curLine, pct: Math.max(10, Math.min(100, Number(pct) || 75)) });
      },
      SpeedJ: (pct) => api.SpeedFactor(pct),
      SpeedL: (pct) => api.SpeedFactor(pct),
      SetSpeed: (pct) => api.SpeedFactor(pct),

      GetPose: () => vPoseMm.slice(),
      GetAngle: () => vQ.slice(),
      print: (...args) => {
        const text = args.map((a) => (typeof a === "object" ? JSON.stringify(a) : String(a))).join(" ");
        logs.push({ line: curLine, text });
        commands.push({ type: "log", line: curLine, text });
      },
      log: (...args) => api.print(...args),
    };

    // Python / Dobot SDK compatibility shims
    const moveObj = {
      MovJ: api.MovJ,
      MovL: api.MovL,
      JointMovJ: api.JointMovJ,
      RelMovJ: api.RelMovJ,
      RelMovL: api.RelMovL,
      RelJointMovJ: api.RelJointMovJ,
      Arc: api.Arc,
      ServoP: api.ServoP,
      ServoJ: api.ServoJ,
      WaitArrive: () => {},
      Sync: api.Sync,
      SpeedFactor: api.SpeedFactor,
      SpeedJ: api.SpeedJ,
      SpeedL: api.SpeedL,
    };

    const dashboardObj = {
      EnableRobot: () => logs.push({ line: curLine, text: "EnableRobot()" }),
      DisableRobot: () => logs.push({ line: curLine, text: "DisableRobot()" }),
      ClearError: () => {},
      ResetRobot: () => {},
      SpeedFactor: api.SpeedFactor,
      SpeedJ: api.SpeedFactor,
      SpeedL: api.SpeedFactor,
      DO: api.DO,
      ToolDO: api.ToolDO,
      GetPose: api.GetPose,
      GetAngle: api.GetAngle,
    };

    const pyHelpers = {
      range: (a, b, step = 1) => {
        const res = [];
        let start = 0, stop = a;
        if (b !== undefined) { start = a; stop = b; }
        if (step === 0) throw new Error("range() step cannot be zero");
        for (let x = start; step > 0 ? x < stop : x > stop; x += step) {
          res.push(x);
          if (res.length > 1000) throw new Error("range() exceeded 1000 items");
        }
        return res;
      },
      len: (x) => (x && x.length !== undefined ? x.length : 0),
      abs: Math.abs,
      min: (...a) => (a.length === 1 && Array.isArray(a[0]) ? Math.min(...a[0]) : Math.min(...a)),
      max: (...a) => (a.length === 1 && Array.isArray(a[0]) ? Math.max(...a[0]) : Math.max(...a)),
      round: (x, n = 0) => {
        const f = Math.pow(10, n);
        return Math.round(x * f) / f;
      },
      int: (x) => Math.trunc(Number(x)),
      float: (x) => Number(x),
      str: (x) => String(x),
      list: (x) => Array.from(x),
      enumerate: (arr) => arr.map((v, i) => [i, v]),
      zip: (...arrs) => {
        const minLen = Math.min(...arrs.map((a) => a.length));
        return Array.from({ length: minLen }, (_, i) => arrs.map((a) => a[i]));
      },
      sin: Math.sin,
      cos: Math.cos,
      tan: Math.tan,
      atan2: Math.atan2,
      sqrt: Math.sqrt,
      pi: Math.PI,
      radians: (d) => d * K.DEG2RAD,
      degrees: (r) => r * K.RAD2DEG,
      math: Object.assign({}, Math, {
        pi: Math.PI,
        tau: Math.PI * 2,
        radians: (d) => d * K.DEG2RAD,
        degrees: (r) => r * K.RAD2DEG,
      }),
      time: {
        sleep: api.Sleep,
      },
      DobotApiMove: function () { return moveObj; },
      DobotApiDashboard: function () { return dashboardObj; },
      move: moveObj,
      dashboard: dashboardObj,
    };

    try {
      if (requestedFormat === "json" || requestedFormat === "csv" || requestedFormat === "gcode" || requestedFormat === "dsl") {
        compileStructured(requestedFormat, source, api);
      } else {
        let jsCode;
        if (requestedFormat === "lua") jsCode = transpileLuaToJS(source);
        else if (requestedFormat === "js") jsCode = instrumentJS(source);
        else jsCode = transpilePythonToJS(source);

        const scope = Object.assign({}, api, pyHelpers, options.namedPoints || {});
        const keys = Object.keys(scope);
        const vals = keys.map((k) => scope[k]);
        // Shadow browser globals so uploaded scripts cannot mutate DOM or network
        const runner = new Function(
          ...keys,
          "window", "document", "globalThis", "self", "fetch", "XMLHttpRequest", "eval",
          `"use strict";\n${jsCode}`
        );
        runner(...vals, undefined, undefined, undefined, undefined, undefined, undefined, undefined);
      }

      return {
        ok: true,
        format: requestedFormat,
        commands,
        logs,
        warnings,
        errors: [],
        previewPoints,
      };
    } catch (err) {
      return {
        ok: false,
        format: requestedFormat,
        commands,
        logs,
        warnings,
        errors: [err && err.message ? err.message : String(err)],
        previewPoints,
      };
    }
  }

  global.NovaScriptRunner = {
    EXAMPLES,
    detectFormat,
    compileScript,
  };
})(typeof window !== "undefined" ? window : globalThis);
