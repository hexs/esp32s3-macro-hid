const MAX_RULES = 32;
const MAX_BYTES = 511;
const MAX_OPS = 64;
const MAX_NVS_BYTES = 12288;

const MAIN_ROWS = [
  [
    ["29","Esc","Esc","",1,"mod"], {gap:1},
    ["3A","F1","F1","",1,""], ["3B","F2","F2","",1,""], ["3C","F3","F3","",1,""], ["3D","F4","F4","",1,""], {gap:0.5},
    ["3E","F5","F5","",1,"fn2"], ["3F","F6","F6","",1,"fn2"], ["40","F7","F7","",1,"fn2"], ["41","F8","F8","",1,"fn2"], {gap:0.5},
    ["42","F9","F9","",1,""], ["43","F10","F10","",1,""], ["44","F11","F11","",1,""], ["45","F12","F12","",1,""]
  ],
  [
    ["35","Grave","\x60","~",1,""],
    ["1E","1","1","!",1,""], ["1F","2","2","@",1,""], ["20","3","3","#",1,""], ["21","4","4","$",1,""], ["22","5","5","%",1,""],
    ["23","6","6","^",1,""], ["24","7","7","&",1,""], ["25","8","8","*",1,""], ["26","9","9","(",1,""], ["27","0","0",")",1,""],
    ["2D","Minus","-","_",1,""], ["2E","Equal","=","+",1,""],
    ["2A","Backspace","Backspace","",2,"mod"]
  ],
  [
    ["2B","Tab","Tab","",1.5,"mod"],
    ["14","Q","Q","",1,""], ["1A","W","W","",1,""], ["08","E","E","",1,""], ["15","R","R","",1,""], ["17","T","T","",1,""],
    ["1C","Y","Y","",1,""], ["18","U","U","",1,""], ["0C","I","I","",1,""], ["12","O","O","",1,""], ["13","P","P","",1,""],
    ["2F","LBracket","[","{",1,""], ["30","RBracket","]","}",1,""], ["31","Backslash","\x5C","|",1.5,""]
  ],
  [
    ["39","CapsLock","Caps Lock","",1.75,"mod"],
    ["04","A","A","",1,""], ["16","S","S","",1,""], ["07","D","D","",1,""], ["09","F","F","",1,""], ["0A","G","G","",1,""],
    ["0B","H","H","",1,""], ["0D","J","J","",1,""], ["0E","K","K","",1,""], ["0F","L","L","",1,""],
    ["33","Semicolon",";",":",1,""], ["34","Quote","\x27","\x22",1,""],
    ["28","Enter","Enter","",2.25,"accent"]
  ],
  [
    ["E1","LShift","Shift","",2.25,"mod"],
    ["1D","Z","Z","",1,""], ["1B","X","X","",1,""], ["06","C","C","",1,""], ["19","V","V","",1,""], ["05","B","B","",1,""],
    ["11","N","N","",1,""], ["10","M","M","",1,""],
    ["36","Comma",",","<",1,""], ["37","Period",".",">",1,""], ["38","Slash","/","?",1,""],
    ["E5","RShift","Shift","",2.75,"mod"]
  ],
  [
    ["E0","LCtrl","Ctrl","",1.25,"mod"], ["E3","LWin","Win","",1.25,"mod"], ["E2","LAlt","Alt","",1.25,"mod"],
    ["2C","Space","Space","",6.25,""],
    ["E6","RAlt","Alt","",1.25,"mod"], ["E7","RWin","Win","",1.25,"mod"], ["65","Menu","Menu","",1.25,"mod"], ["E4","RCtrl","Ctrl","",1.25,"mod"]
  ]
];

const NAV_ROWS = [
  [ ["46","PrtSc","PrtSc","",1,"fn2"], ["47","ScrLk","ScrLk","",1,"fn2"], ["48","Pause","Pause","",1,"fn2"] ],
  [ ["49","Ins","Ins","",1,"mod"], ["4A","Home","Home","",1,"mod"], ["4B","PgUp","PgUp","",1,"mod"] ],
  [ ["4C","Del","Del","",1,"mod"], ["4D","End","End","",1,"mod"], ["4E","PgDn","PgDn","",1,"mod"] ],
  [ {emptyRow:true} ],
  [ {gap:1}, ["52","Up","▲","",1,"arr"], {gap:1} ],
  [ ["50","Left","◀","",1,"arr"], ["51","Down","▼","",1,"arr"], ["4F","Right","▶","",1,"arr"] ]
];

const NUMPAD_KEYS = [
  ["53","NumLock","Num","",1,1,"mod"], ["54","KP_Slash","/","",1,1,"mod"], ["55","KP_Asterisk","*","",1,1,"mod"], ["56","KP_Minus","-","",1,1,"mod"],
  ["5F","KP_7","7","Home",1,1,""], ["60","KP_8","8","▲",1,1,""], ["61","KP_9","9","PgUp",1,1,""], ["57","KP_Plus","+","",1,2,"mod"],
  ["5C","KP_4","4","◀",1,1,""], ["5D","KP_5","5","",1,1,""], ["5E","KP_6","6","▶",1,1,""],
  ["59","KP_1","1","End",1,1,""], ["5A","KP_2","2","▼",1,1,""], ["5B","KP_3","3","PgDn",1,1,""], ["58","KP_Enter","Enter","",1,2,"accent"],
  ["62","KP_0","0","Ins",2,1,""], ["63","KP_Dot",".","Del",1,1,""]
];

const MOUSE_INPUTS = [
  {hex:"F0", name:"M_Left",    mainLbl:"L-Click", topLbl:"M1", slot:"slotMLeft",     cls:"accent"},
  {hex:"F1", name:"M_Right",   mainLbl:"R-Click", topLbl:"M2", slot:"slotMRight",    cls:""},
  {hex:"F2", name:"M_Middle",  mainLbl:"Mid",     topLbl:"M3", slot:"slotMMiddle",   cls:"mod"},
  {hex:"F5", name:"WheelUp",   mainLbl:"▲ Up",    topLbl:"",   slot:"slotWheelUp",   cls:"fn2"},
  {hex:"F6", name:"WheelDown", mainLbl:"▼ Dn",    topLbl:"",   slot:"slotWheelDown", cls:"fn2"},
  {hex:"F4", name:"M_Forward", mainLbl:"Fwd",     topLbl:"M5", slot:"mouseSideRail", cls:"mod"},
  {hex:"F3", name:"M_Back",    mainLbl:"Back",    topLbl:"M4", slot:"mouseSideRail", cls:"mod"}
];

const MOUSE_BUTTON_INDEX_TO_HEX = {
  0: "F0", // Left
  1: "F2", // Middle
  2: "F1", // Right
  3: "F3", // Back (M4)
  4: "F4"  // Forward (M5)
};

const ALIAS_MAP = {
  "l-ctrl":"E0","r-ctrl":"E4","ctrl":"E0",
  "l-shift":"E1","r-shift":"E5","shift":"E1",
  "l-alt":"E2","r-alt":"E6","alt":"E2",
  "l-gui":"E3","r-gui":"E7","win":"E3",
  "caps":"39","bksp":"2A","return":"28","spacebar":"2C","delete":"4C","insert":"49",
  "lmb":"F0","mouse1":"F0",
  "rmb":"F1","mouse2":"F1",
  "mmb":"F2","mouse3":"F2",
  "mb4":"F3","mouse4":"F3",
  "mb5":"F4","mouse5":"F4",
  "scrollup":"F5","mwu":"F5",
  "scrolldown":"F6","mwd":"F6"
};

// Mapping W3C KeyboardEvent.code -> ANSI 104 HID Hex
const BROWSER_CODE_TO_HEX = {
  Escape:"29", F1:"3A", F2:"3B", F3:"3C", F4:"3D", F5:"3E", F6:"3F", F7:"40", F8:"41", F9:"42", F10:"43", F11:"44", F12:"45",
  PrintScreen:"46", ScrollLock:"47", Pause:"48",
  Backquote:"35", Digit1:"1E", Digit2:"1F", Digit3:"20", Digit4:"21", Digit5:"22",
  Digit6:"23", Digit7:"24", Digit8:"25", Digit9:"26", Digit0:"27", Minus:"2D", Equal:"2E", Backspace:"2A",
  Insert:"49", Home:"4A", PageUp:"4B", NumLock:"53", NumpadDivide:"54", NumpadMultiply:"55", NumpadSubtract:"56",
  Tab:"2B", KeyQ:"14", KeyW:"1A", KeyE:"08", KeyR:"15", KeyT:"17", KeyY:"1C", KeyU:"18", KeyI:"0C", KeyO:"12", KeyP:"13",
  BracketLeft:"2F", BracketRight:"30", Backslash:"31", Delete:"4C", End:"4D", PageDown:"4E",
  Numpad7:"5F", Numpad8:"60", Numpad9:"61", NumpadAdd:"57",
  CapsLock:"39", KeyA:"04", KeyS:"16", KeyD:"07", KeyF:"09", KeyG:"0A", KeyH:"0B", KeyJ:"0D", KeyK:"0E", KeyL:"0F",
  Semicolon:"33", Quote:"34", Enter:"28", Numpad4:"5C", Numpad5:"5D", Numpad6:"5E",
  ShiftLeft:"E1", KeyZ:"1D", KeyX:"1B", KeyC:"06", KeyV:"19", KeyB:"05", KeyN:"11", KeyM:"10",
  Comma:"36", Period:"37", Slash:"38", ShiftRight:"E5", ArrowUp:"52",
  Numpad1:"59", Numpad2:"5A", Numpad3:"5B", NumpadEnter:"58",
  ControlLeft:"E0", MetaLeft:"E3", OSLeft:"E3", AltLeft:"E2", Space:"2C",
  AltRight:"E6", MetaRight:"E7", OSRight:"E7", ContextMenu:"65", ControlRight:"E4",
  ArrowLeft:"50", ArrowDown:"51", ArrowRight:"4F", Numpad0:"62", NumpadDecimal:"63"
};

const ALL_KEYS = [];
const HEX_TO_KEY = {};
const NAME_TO_HEX = {};

let rules = [];
let isDirty = false;
let selectedKey = null;
let ctxKey = null;
let modalKey = null;
let copiedScript = "";
let liveTesterOn = false;
let lastTestedKey = null;

function registerKey(kObj){
  ALL_KEYS.push(kObj);
  HEX_TO_KEY[kObj.hex] = kObj;
  NAME_TO_HEX[kObj.name.toLowerCase()] = kObj.hex;
}

function unitCss(u){
  return `calc(var(--pitch) * ${u} - var(--gap))`;
}

function createKeyElement(hex, name, mainLbl, topLbl, cls){
  const kObj = {hex: hex.toUpperCase(), name, mainLbl, topLbl};
  registerKey(kObj);

  const el = document.createElement("div");
  el.className = "key" + (cls ? " " + cls : "") + (topLbl ? " dual" : "");
  el.dataset.hex = kObj.hex;
  if(topLbl){
    const sTop = document.createElement("span");
    sTop.className = "top-lbl";
    sTop.textContent = topLbl;
    const sMain = document.createElement("span");
    sMain.className = "main-lbl";
    sMain.textContent = mainLbl;
    el.appendChild(sTop);
    el.appendChild(sMain);
  } else {
    el.textContent = mainLbl;
  }

  el.addEventListener("click", (e) => {
    e.stopPropagation();
    selectKey(kObj);
  });
  el.addEventListener("dblclick", (e) => {
    e.stopPropagation();
    selectKey(kObj);
    openEditorModal(kObj);
  });
  el.addEventListener("contextmenu", (e) => {
    e.preventDefault();
    e.stopPropagation();
    selectKey(kObj);
    openCtxMenu(e, kObj);
  });
  kObj.el = el;
  return el;
}

function buildKeyboardDOM(){
  const renderRows = (rowsData, containerId) => {
    const zone = document.getElementById(containerId);
    rowsData.forEach((row, rIdx) => {
      if(row.length === 1 && row[0].emptyRow){
        const empty = document.createElement("div");
        empty.className = "kb-empty-row";
        zone.appendChild(empty);
        return;
      }
      const rEl = document.createElement("div");
      rEl.className = "kb-row" + (rIdx === 0 ? " fn-row" : "");
      row.forEach(item => {
        if(item.gap){
          const sp = document.createElement("div");
          sp.className = "kb-spacer";
          sp.style.width = unitCss(item.gap);
          rEl.appendChild(sp);
        } else {
          const [hex, name, mainLbl, topLbl, u, cls] = item;
          const kEl = createKeyElement(hex, name, mainLbl, topLbl, cls);
          kEl.style.width = unitCss(u);
          rEl.appendChild(kEl);
        }
      });
      zone.appendChild(rEl);
    });
  };

  renderRows(MAIN_ROWS, "zoneMain");
  renderRows(NAV_ROWS, "zoneNav");

  const npGrid = document.getElementById("gridNumpad");
  NUMPAD_KEYS.forEach(item => {
    const [hex, name, mainLbl, subLbl, cSpan, rSpan, cls] = item;
    const kEl = createKeyElement(hex, name, mainLbl, subLbl, cls);
    if(cSpan > 1) kEl.style.gridColumn = `span ${cSpan}`;
    if(rSpan > 1) kEl.style.gridRow = `span ${rSpan}`;
    npGrid.appendChild(kEl);
  });

  MOUSE_INPUTS.forEach(m => {
    const kEl = createKeyElement(m.hex, m.name, m.mainLbl, m.topLbl, m.cls);
    const slotEl = document.getElementById(m.slot);
    if(slotEl) slotEl.appendChild(kEl);
  });

  Object.entries(ALIAS_MAP).forEach(([alias, hex]) => {
    NAME_TO_HEX[alias] = hex;
  });

  const insSel = document.getElementById("insertKeySelect");
  const pairSel = document.getElementById("pairKeySelect");
  ALL_KEYS.forEach(k => {
    insSel.add(new Option(`${k.name} (0x${k.hex})`, k.name));
    pairSel.add(new Option(`คู่กับ: ${k.name}`, k.name));
  });
}

function defaultScriptFor(keyName){
  if(keyName === "WheelUp") return "on_press:\n    mouse_wheel 1";
  if(keyName === "WheelDown") return "on_press:\n    mouse_wheel -1";
  return `on_press:\n    press ${keyName}\n\non_release:\n    release ${keyName}`;
}

function findRuleByHex(hex){
  return rules.find(r => (r.trigger || "").toUpperCase() === hex.toUpperCase());
}

function computeSerializedBytes(arr){
  return new TextEncoder().encode(JSON.stringify(arr)).length;
}

function updateNvsMeter(){
  const used = computeSerializedBytes(rules);
  const pct = Math.min(100, (used / MAX_NVS_BYTES) * 100);
  const fill = document.getElementById("nvsMeterFill");
  fill.style.width = pct.toFixed(1) + "%";
  fill.className = "meter-fill" + (pct > 90 ? " crit" : (pct > 70 ? " warn" : ""));
  document.getElementById("nvsMeterText").textContent = `${used} / ${MAX_NVS_BYTES} B`;
}

function markDirty(val){
  isDirty = val;
  document.getElementById("dirtyBadge").style.display = val ? "inline-flex" : "none";
}

function showBanner(msg, isErr){
  const b = document.getElementById("bannerBox");
  b.className = "banner " + (isErr ? "err" : "ok");
  b.textContent = msg;
}

function escapeHtml(str){
  return (str || "").replace(/&/g,"&amp;").replace(/</g,"&lt;").replace(/>/g,"&gt;");
}

function refreshUI(){
  ALL_KEYS.forEach(k => {
    const r = findRuleByHex(k.hex);
    if(r){
      k.el.classList.add("has-script");
      k.el.title = `[${k.name} — Custom Script]\n${r.script}`;
    } else {
      k.el.classList.remove("has-script");
      k.el.title = `${k.name} (0x${k.hex}) — Default Pass-through\nคลิกขวาเพื่อ Set Script`;
    }
    k.el.classList.toggle("selected", Boolean(selectedKey && selectedKey.hex === k.hex));
  });
  document.getElementById("ruleCountBadge").textContent = `ปุ่มที่มีสคริปต์: ${rules.length} / ${MAX_RULES}`;
  updateNvsMeter();
  updateInspectBar();
  renderSummaryTable();
}

function selectKey(kObj){
  selectedKey = kObj;
  document.getElementById("btnQuickEdit").disabled = false;
  refreshUI();
}

function updateInspectBar(){
  const el = document.getElementById("inspectText");
  if(!selectedKey){
    el.innerHTML = "คลิกซ้ายเลือกปุ่มเพื่อดูสถานะ หรือ <b>คลิกขวาที่ปุ่ม -&gt; Set Script</b> เพื่อเขียนสคริปต์ควบคุม";
    return;
  }
  const r = findRuleByHex(selectedKey.hex);
  const statusTxt = r
    ? `<span style="color:#00e676;font-weight:700;">ตั้งค่า Custom Script ไว้แล้ว (${new TextEncoder().encode(r.script).length} B)</span>`
    : "<span>ค่าเริ่มต้น (Default Pass-through)</span>";
  el.innerHTML = `ปุ่มที่เลือก: <b>${selectedKey.name}</b> (ชื่อใช้ในสคริปต์: <code>${selectedKey.name}</code> | HID <code>0x${selectedKey.hex}</code>) — สถานะ: ${statusTxt}`;
}

function openEditorForSelected(){
  if(selectedKey) openEditorModal(selectedKey);
}

/* Summary Table */
function renderSummaryTable(){
  const tbody = document.getElementById("summaryTableBody");
  const q = (document.getElementById("searchFilter").value || "").trim().toLowerCase();
  document.getElementById("summaryCount").textContent = String(rules.length);

  const filtered = rules.filter(r => {
    const kObj = HEX_TO_KEY[(r.trigger || "").toUpperCase()];
    const kName = (kObj ? kObj.name : (r.key || r.trigger || "")).toLowerCase();
    const hex = (r.trigger || "").toLowerCase();
    const scr = (r.script || "").toLowerCase();
    return !q || kName.includes(q) || hex.includes(q) || scr.includes(q);
  });

  if(!filtered.length){
    tbody.innerHTML = `<tr><td colspan="5" style="color:var(--muted);text-align:center;padding:22px;">${
      rules.length ? "ไม่พบสคริปต์ที่ตรงกับคำค้นหา" : "ยังไม่มีปุ่มที่ตั้งสคริปต์ไว้ — คลิกขวาที่ปุ่มใดก็ได้บนคีย์บอร์ดด้านบนแล้วเลือก Set Script"
    }</td></tr>`;
    return;
  }

  let html = "";
  filtered.forEach(r => {
    const hex = (r.trigger || "").toUpperCase();
    const kObj = HEX_TO_KEY[hex];
    const kName = kObj ? kObj.name : (r.key || hex);
    const diag = validateKeyScriptJS(r.script || "");
    const bytes = new TextEncoder().encode(r.script || "").length;

    let badges = "";
    if(diag.ok){
      if(diag.counts.init > 0) badges += `<span class="ev-tag">init (${diag.counts.init})</span>`;
      if(diag.counts.press > 0) badges += `<span class="ev-tag">on_press (${diag.counts.press})</span>`;
      if(diag.counts.release > 0) badges += `<span class="ev-tag">on_release (${diag.counts.release})</span>`;
      badges += diag.hasDelay
        ? `<span class="ev-tag async">⏱️ Async / While</span>`
        : `<span class="ev-tag fast">⚡ Zero-Latency</span>`;
    } else {
      badges = `<span class="ev-tag" style="border-color:#ff5252;color:#ff8a80;">Syntax Error</span>`;
    }

    html += `<tr>
      <td><span class="key-chip ${hex.startsWith('F') ? 'mouse-chip' : ''}" onclick="focusAndEditHex('${hex}')">${escapeHtml(kName)} <small style="color:#8b949e;">0x${hex}</small></span></td>
      <td>${badges}</td>
      <td><pre class="code-preview">${escapeHtml(r.script || "")}</pre></td>
      <td style="font-family:Consolas,monospace;color:var(--muted);">${bytes} B</td>
      <td>
        <button onclick="focusAndEditHex('${hex}')" style="padding:5px 9px;font-size:0.78rem;">📝 แก้ไข</button>
        <button onclick="copyByHex('${hex}')" style="padding:5px 9px;font-size:0.78rem;">📋</button>
        <button class="btn-danger" onclick="deleteByHex('${hex}')" style="padding:5px 9px;font-size:0.78rem;">🗑️</button>
      </td>
    </tr>`;
  });
  tbody.innerHTML = html;
}

function focusAndEditHex(hex){
  const kObj = HEX_TO_KEY[hex];
  if(!kObj) return;
  selectKey(kObj);
  openEditorModal(kObj);
}

function copyByHex(hex){
  const r = findRuleByHex(hex);
  const kObj = HEX_TO_KEY[hex];
  if(!r) return;
  copiedScript = r.script;
  if(navigator.clipboard) navigator.clipboard.writeText(copiedScript).catch(()=>{});
  showBanner(`คัดลอกสคริปต์ของปุ่ม ${kObj ? kObj.name : hex} แล้ว`, false);
}

function deleteByHex(hex){
  const kObj = HEX_TO_KEY[hex];
  removeRuleInMemory(hex);
  markDirty(true);
  refreshUI();
  showBanner(`ลบสคริปต์ปุ่ม ${kObj ? kObj.name : hex} ออกจากรายการแล้ว (กด บันทึกลงบอร์ด เพื่อบันทึกถาวร)`, false);
}

/* Export / Import JSON Profile */
function exportProfileJSON(){
  const payload = {
    app: "ESP32S3_KeyScript_Studio",
    version: 2,
    exported_at: new Date().toISOString(),
    dpi_config: {...dpiState},
    rules: rules.map(r => ({
      trigger: (r.trigger || "").toUpperCase(),
      key: (HEX_TO_KEY[(r.trigger || "").toUpperCase()] || {}).name || r.key || r.trigger,
      script: r.script || ""
    }))
  };
  const blob = new Blob([JSON.stringify(payload, null, 2)], {type: "application/json"});
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = "esp32s3_keyscript_profile.json";
  document.body.appendChild(a);
  a.click();
  a.remove();
  URL.revokeObjectURL(url);
  showBanner(`ส่งออกโปรไฟล์สำเร็จ (${rules.length} ปุ่ม)`, false);
}

function triggerImportJSON(){
  document.getElementById("importFileInput").click();
}

function handleImportFile(ev){
  const file = ev.target.files && ev.target.files[0];
  ev.target.value = "";
  if(!file) return;

  const reader = new FileReader();
  reader.onload = () => {
    try {
      const parsed = JSON.parse(String(reader.result || ""));
      const list = Array.isArray(parsed) ? parsed : (parsed && Array.isArray(parsed.rules) ? parsed.rules : null);
      if(!list) throw new Error("รูปแบบไฟล์ JSON ไม่ถูกต้อง (ต้องเป็น Array หรือมีฟิลด์ rules)");

      const dedupMap = new Map();
      for(let i = 0; i < list.length; i++){
        const item = list[i] || {};
        const rawKey = item.key || item.trigger || "";
        const hex = resolveKeyJS(String(rawKey));
        if(!hex) throw new Error(`รายการที่ ${i + 1}: ไม่รู้จักปุ่ม '${rawKey}'`);
        if(typeof item.script !== "string") throw new Error(`รายการที่ ${i + 1} (${rawKey}): ไม่มีข้อมูล script`);

        const check = validateKeyScriptJS(item.script);
        if(!check.ok) throw new Error(`[ปุ่ม ${HEX_TO_KEY[hex] ? HEX_TO_KEY[hex].name : hex}] ${check.err}`);

        const kName = HEX_TO_KEY[hex] ? HEX_TO_KEY[hex].name : String(rawKey);
        dedupMap.set(hex, {trigger: hex, key: kName, script: item.script});
      }

      const importedRules = Array.from(dedupMap.values());
      if(importedRules.length > MAX_RULES){
        throw new Error(`จำนวนปุ่มในไฟล์ (${importedRules.length}) เกินขีดจำกัดสูงสุด ${MAX_RULES} ปุ่ม`);
      }
      const totalBytes = computeSerializedBytes(importedRules);
      if(totalBytes > MAX_NVS_BYTES){
        throw new Error(`ขนาดข้อมูลรวม (${totalBytes} B) เกินความจุ NVS สูงสุด ${MAX_NVS_BYTES} B`);
      }

      rules = importedRules;
      if(parsed && parsed.dpi_config && typeof parsed.dpi_config === "object"){
        const dc = parsed.dpi_config;
        if(typeof dc.base_dpi === "number") dpiState.base_dpi = Math.max(100, Math.min(32000, Math.round(dc.base_dpi)));
        if(typeof dc.scale_pct === "number") dpiState.scale_pct = clampDpiPctJS(dc.scale_pct);
        if(Array.isArray(dc.stages) && dc.stages.length >= 1 && dc.stages.length <= 5){
          dpiState.stages = dc.stages.map(clampDpiPctJS);
        }
        if(typeof dc.active_stage === "number") dpiState.active_stage = dc.active_stage;
        renderDpiUI();
        if(serialConnected) applyDpiConfig(true);
      }
      markDirty(true);
      refreshUI();
      showBanner(`นำเข้าโปรไฟล์สำเร็จ (${rules.length} ปุ่ม) — กด "บันทึกลงบอร์ด" เพื่อเขียนลง NVS Flash`, false);
    } catch(err){
      showBanner("นำเข้าไฟล์ .json ไม่สำเร็จ: " + err.message, true);
    }
  };
  reader.readAsText(file, "utf-8");
}

/* Live Key Tester Mode */
let wheelFlashTimer = null;

function clearAllLiveDown(){
  ALL_KEYS.forEach(k => k.el.classList.remove("live-down"));
}

function toggleLiveTester(){
  liveTesterOn = !liveTesterOn;
  const btn = document.getElementById("btnLiveTester");
  const bar = document.getElementById("testerBar");
  btn.classList.toggle("active", liveTesterOn);
  btn.textContent = liveTesterOn ? "🧪 Live Tester: ON" : "🧪 Live Tester: OFF";
  bar.classList.toggle("open", liveTesterOn);
  if(!liveTesterOn){
    clearAllLiveDown();
  }
}

function editLastTestedKey(){
  if(lastTestedKey){
    openEditorModal(lastTestedKey);
  }
}

window.addEventListener("blur", clearAllLiveDown);

window.addEventListener("keydown", (e) => {
  if(e.key === "Escape" && !document.getElementById("editorModal").classList.contains("open")){
    closeCtxMenu();
  }
  if(!liveTesterOn) return;
  if(document.getElementById("editorModal").classList.contains("open")) return;
  const tag = (e.target && e.target.tagName) ? e.target.tagName.toLowerCase() : "";
  if(tag === "input" || tag === "textarea" || tag === "select") return;

  const hex = BROWSER_CODE_TO_HEX[e.code];
  if(!hex) return;
  e.preventDefault();

  const kObj = HEX_TO_KEY[hex];
  if(!kObj) return;
  kObj.el.classList.add("live-down");
  lastTestedKey = kObj;
  selectKey(kObj);
  document.getElementById("btnEditLastTested").disabled = false;
  const hasScr = findRuleByHex(hex) ? "มี Custom Script" : "Default Pass-through";
  document.getElementById("testerReadout").innerHTML =
    `🟢 <b>กดปุ่มคีย์บอร์ด (KEYDOWN):</b> ชื่อในสคริปต์ <code>${kObj.name}</code> | รหัส <code>0x${hex}</code> (${hasScr})`;
});

window.addEventListener("keyup", (e) => {
  if(!liveTesterOn) return;
  if(document.getElementById("editorModal").classList.contains("open")) return;
  const tag = (e.target && e.target.tagName) ? e.target.tagName.toLowerCase() : "";
  if(tag === "input" || tag === "textarea" || tag === "select") return;

  const hex = BROWSER_CODE_TO_HEX[e.code];
  if(!hex) return;
  e.preventDefault();

  const kObj = HEX_TO_KEY[hex];
  if(!kObj) return;
  kObj.el.classList.remove("live-down");
  document.getElementById("testerReadout").innerHTML =
    `⚪ <b>ปล่อยปุ่มคีย์บอร์ด (KEYUP):</b> ชื่อในสคริปต์ <code>${kObj.name}</code> | รหัส <code>0x${hex}</code>`;
});

(function bindMouseTestPad(){
  const pad = document.getElementById("mouseTestPad");
  if(!pad) return;
  pad.addEventListener("contextmenu", (e) => e.preventDefault());
  pad.addEventListener("mousedown", (e) => {
    if(!liveTesterOn) return;
    e.preventDefault();
    const hex = MOUSE_BUTTON_INDEX_TO_HEX[e.button];
    const kObj = hex ? HEX_TO_KEY[hex] : null;
    if(!kObj) return;
    kObj.el.classList.add("live-down");
    lastTestedKey = kObj;
    selectKey(kObj);
    document.getElementById("btnEditLastTested").disabled = false;
    const hasScr = findRuleByHex(hex) ? "มี Custom Script" : "Default Pass-through";
    document.getElementById("testerReadout").innerHTML =
      `🟢 <b>คลิกเมาส์ (MOUSEDOWN):</b> ชื่อในสคริปต์ <code>${kObj.name}</code> | รหัส <code>0x${hex}</code> (${hasScr})`;
  });
  window.addEventListener("mouseup", (e) => {
    if(!liveTesterOn) return;
    const hex = MOUSE_BUTTON_INDEX_TO_HEX[e.button];
    const kObj = hex ? HEX_TO_KEY[hex] : null;
    if(!kObj || !kObj.el.classList.contains("live-down")) return;
    kObj.el.classList.remove("live-down");
    document.getElementById("testerReadout").innerHTML =
      `⚪ <b>ปล่อยคลิกเมาส์ (MOUSEUP):</b> ชื่อในสคริปต์ <code>${kObj.name}</code> | รหัส <code>0x${hex}</code>`;
  });
  pad.addEventListener("wheel", (e) => {
    if(!liveTesterOn) return;
    e.preventDefault();
    if(e.deltaY === 0) return;
    const hex = e.deltaY < 0 ? "F5" : "F6";
    const kObj = HEX_TO_KEY[hex];
    if(!kObj) return;
    kObj.el.classList.add("live-down");
    clearTimeout(wheelFlashTimer);
    wheelFlashTimer = setTimeout(() => kObj.el.classList.remove("live-down"), 180);
    lastTestedKey = kObj;
    selectKey(kObj);
    document.getElementById("btnEditLastTested").disabled = false;
    document.getElementById("testerReadout").innerHTML =
      `🟢 <b>หมุนลูกกลิ้งเมาส์ (WHEEL):</b> ชื่อในสคริปต์ <code>${kObj.name}</code> | รหัส <code>0x${hex}</code>`;
  }, {passive: false});
})();

/* Context Menu */
function openCtxMenu(e, kObj){
  ctxKey = kObj;
  const menu = document.getElementById("ctxMenu");
  document.getElementById("ctxHeader").textContent = `ปุ่ม: ${kObj.name} (0x${kObj.hex})`;
  const hasRule = Boolean(findRuleByHex(kObj.hex));
  document.getElementById("ctxResetItem").classList.toggle("disabled", !hasRule);
  document.getElementById("ctxPasteItem").classList.toggle("disabled", !copiedScript);

  menu.style.display = "block";
  const x = Math.min(e.clientX, window.innerWidth - 225);
  const y = Math.min(e.clientY, window.innerHeight - 190);
  menu.style.left = Math.max(8, x) + "px";
  menu.style.top = Math.max(8, y) + "px";
}

function closeCtxMenu(){
  document.getElementById("ctxMenu").style.display = "none";
}

function ctxAction(act){
  const k = ctxKey;
  closeCtxMenu();
  if(!k) return;
  if(act === "edit"){
    openEditorModal(k);
  } else if(act === "copy"){
    const r = findRuleByHex(k.hex);
    copiedScript = r ? r.script : defaultScriptFor(k.name);
    if(navigator.clipboard) navigator.clipboard.writeText(copiedScript).catch(()=>{});
    showBanner(`คัดลอกสคริปต์ของปุ่ม ${k.name} แล้ว`, false);
  } else if(act === "paste"){
    if(!copiedScript) return;
    const check = validateKeyScriptJS(copiedScript);
    if(!check.ok){
      showBanner(`วางสคริปต์ไม่ได้: ${check.err}`, true);
      return;
    }
    if(!upsertRuleInMemory(k, copiedScript)) return;
    markDirty(true);
    refreshUI();
    showBanner(`วางสคริปต์ลงปุ่ม ${k.name} แล้ว (กด บันทึกลงบอร์ด เพื่อใช้งานจริง)`, false);
  } else if(act === "reset"){
    removeRuleInMemory(k.hex);
    markDirty(true);
    refreshUI();
    showBanner(`รีเซ็ตปุ่ม ${k.name} กลับเป็นค่าเริ่มต้นแล้ว (กด บันทึกลงบอร์ด เพื่อบันทึก)`, false);
  }
}

document.addEventListener("click", () => closeCtxMenu());

/* Client-Side KeyScript Validator */
function resolveKeyJS(tok){
  const clean = (tok || "").replace(/\s+/g, "").toLowerCase();
  if(!clean) return null;
  if(NAME_TO_HEX[clean]) return NAME_TO_HEX[clean];
  if(clean.startsWith("0x") && clean.length > 2){
    const v = parseInt(clean.slice(2), 16);
    if(!Number.isNaN(v) && v >= 0 && v <= 255 && /^[0-9a-f]+$/.test(clean.slice(2))) return v.toString(16).toUpperCase().padStart(2,"0");
  }
  if(clean.length === 2 && /^[0-9a-f]{2}$/.test(clean)){
    return clean.toUpperCase();
  }
  return null;
}

const IDENT_RE = /^[A-Za-z_][A-Za-z0-9_]*$/;
const INT_RE = /^-?\d+$/;

function stripCommentJS(line){
  let inSq = false, inDq = false;
  for(let i = 0; i < line.length; i++){
    const ch = line[i];
    if(ch === "'" && !inDq) inSq = !inSq;
    else if(ch === '"' && !inSq) inDq = !inDq;
    else if(!inSq && !inDq){
      if(ch === "#" || (ch === "/" && line[i + 1] === "/")){
        return line.slice(0, i);
      }
    }
  }
  return line;
}

function parseCondJS(rawCond, lineNo){
  let c = rawCond.trim();
  if(c.toLowerCase() === "true" || c === "1") return null;
  if(c.toLowerCase().startsWith("not ")){
    c = c.slice(4).trim();
  }
  const cl = c.toLowerCase();
  let inner = null;
  if(cl.startsWith("is_virt_down(") && cl.endsWith(")")) inner = c.slice(13, -1);
  else if(cl.startsWith("is_phys_down(") && cl.endsWith(")")) inner = c.slice(13, -1);
  else if(cl.startsWith("down(") && cl.endsWith(")")) inner = c.slice(5, -1);

  if(inner !== null){
    if(!resolveKeyJS(inner)){
      return `บรรทัด ${lineNo}: ไม่รู้จักชื่อปุ่ม '${inner.trim()}'`;
    }
    return null;
  }

  const cmpOps = ["==", "!=", "<=", ">=", "<", ">"];
  for(const op of cmpOps){
    const pos = c.indexOf(op);
    if(pos !== -1){
      const lhs = c.slice(0, pos).trim();
      const rhs = c.slice(pos + op.length).trim();
      if(!IDENT_RE.test(lhs)) return `บรรทัด ${lineNo}: ชื่อตัวแปร '${lhs}' ไม่ถูกต้อง`;
      if(!INT_RE.test(rhs) && !IDENT_RE.test(rhs)) return `บรรทัด ${lineNo}: ค่าเปรียบเทียบ '${rhs}' ไม่ถูกต้อง`;
      return null;
    }
  }
  return `บรรทัด ${lineNo}: เงื่อนไข '${rawCond}' ไม่ถูกต้อง`;
}

function validateAssignJS(s, lineNo){
  const cOps = ["+=", "-=", "*=", "/=", "%="];
  for(const op of cOps){
    const pos = s.indexOf(op);
    if(pos !== -1){
      const lhs = s.slice(0, pos).trim();
      const rhs = s.slice(pos + 2).trim();
      if(!IDENT_RE.test(lhs)) return {err:`บรรทัด ${lineNo}: ชื่อตัวแปร '${lhs}' ไม่ถูกต้อง`};
      if(!INT_RE.test(rhs) && !IDENT_RE.test(rhs)) return {err:`บรรทัด ${lineNo}: ค่า '${rhs}' ไม่ถูกต้อง`};
      return {ops:1};
    }
  }
  const eq = s.indexOf("=");
  if(eq === -1 || s[eq + 1] === "=") return {err:`บรรทัด ${lineNo}: รูปแบบการกำหนดค่าไม่ถูกต้อง`};
  const lhs = s.slice(0, eq).trim();
  const rhs = s.slice(eq + 1).trim();
  if(!IDENT_RE.test(lhs)) return {err:`บรรทัด ${lineNo}: ชื่อตัวแปร '${lhs}' ไม่ถูกต้อง`};

  let opIdx = -1;
  for(let i = 1; i < rhs.length; i++){
    if("+-*/%".includes(rhs[i])){ opIdx = i; break; }
  }
  if(opIdx === -1){
    if(!INT_RE.test(rhs) && !IDENT_RE.test(rhs)) return {err:`บรรทัด ${lineNo}: ค่า '${rhs}' ไม่ถูกต้อง`};
    return {ops:1};
  }
  const a = rhs.slice(0, opIdx).trim();
  const b = rhs.slice(opIdx + 1).trim();
  if((!INT_RE.test(a) && !IDENT_RE.test(a)) || (!INT_RE.test(b) && !IDENT_RE.test(b))){
    return {err:`บรรทัด ${lineNo}: นิพจน์คณิตศาสตร์ '${rhs}' ไม่ถูกต้อง`};
  }
  return {ops:2};
}

function validatePrintJS(s, lineNo){
  if(!/^print(\s|$)/i.test(s)) return `บรรทัด ${lineNo}: รูปแบบ print ไม่ถูกต้อง`;
  const inner = s.slice(5).trim();
  if(!inner) return null;
  if(inner.startsWith('"') || inner.startsWith("'")){
    const q = inner[0];
    const endq = inner.indexOf(q, 1);
    if(endq === -1) return `บรรทัด ${lineNo}: ข้อความใน print ไม่มีเครื่องหมายปิด ${q}`;
    const after = inner.slice(endq + 1);
    if(after && !/^\s/.test(after)) return `บรรทัด ${lineNo}: ต้องเว้นวรรคหลังข้อความใน print`;
    const rest = after.trim();
    if(!rest) return null;
    if(!IDENT_RE.test(rest)) return `บรรทัด ${lineNo}: ตัวแปร '${rest}' ใน print ไม่ถูกต้อง (ห้ามใส่ลูกน้ำ ,)`;
    return null;
  }
  if(!IDENT_RE.test(inner)) return `บรรทัด ${lineNo}: ตัวแปร '${inner}' ใน print ไม่ถูกต้อง (ไม่ต้องใส่วงเล็บ)`;
  return null;
}

function validateKeyScriptJS(src){
  const bytes = new TextEncoder().encode(src || "").length;
  if(bytes > MAX_BYTES){
    return {ok:false, bytes, err:`ความยาวสคริปต์เกินกำหนด (${bytes} / ${MAX_BYTES} bytes)`};
  }
  const counts = {init:0, press:0, release:0};
  let hasDelay = false;
  let cur = null;
  let stack = [];
  const lines = (src || "").split(/\r?\n/);

  for(let idx = 0; idx < lines.length; idx++){
    const lineNo = idx + 1;
    const line = stripCommentJS(lines[idx]);

    let indent = 0, i = 0;
    while(i < line.length && (line[i] === " " || line[i] === "\t")){
      indent += (line[i] === "\t") ? 4 : 1;
      i++;
    }
    const s = line.slice(i).trim();
    if(!s) continue;

    if(indent === 0 && s.endsWith(":")){
      const hdr = s.slice(0, -1).trim().toLowerCase();
      if(hdr === "on_press" || hdr === "press") cur = "press";
      else if(hdr === "on_release" || hdr === "release") cur = "release";
      else {
        return {ok:false, bytes, err:`บรรทัด ${lineNo}: ไม่รู้จักหัวข้ออีเวนต์ '${s}' (ใช้ได้เฉพาะ on_press: หรือ on_release:)`};
      }
      stack = [];
      continue;
    }

    if(!cur){
      if(indent === 0 && s.includes("=")){
        const aRes = validateAssignJS(s, lineNo);
        if(aRes.err) return {ok:false, bytes, err:aRes.err};
        counts.init += aRes.ops;
        if(counts.init > 16) return {ok:false, bytes, err:`บรรทัด ${lineNo}: คำสั่งกำหนดค่าเริ่มต้นด้านบนสุดเกิน 16 ขั้นตอน`};
        continue;
      }
      return {ok:false, bytes, err:`บรรทัด ${lineNo}: คำสั่งต้องอยู่ภายในบล็อก on_press: หรือ on_release: (ด้านบนสุดใส่ได้เฉพาะประกาศตัวแปร เช่น i = 0)`};
    }

    const sl = s.toLowerCase();
    if(sl === "else:" || sl === "else"){
      while(stack.length && stack[stack.length - 1].indent > indent) stack.pop();
      if(!stack.length || stack[stack.length - 1].indent !== indent || stack[stack.length - 1].isElse || stack[stack.length - 1].isWhile){
        return {ok:false, bytes, err:`บรรทัด ${lineNo}: 'else:' ไม่มี 'if' ที่ย่อหน้าตรงกัน`};
      }
      counts[cur] += 1;
      if(counts[cur] > MAX_OPS) return {ok:false, bytes, err:`บรรทัด ${lineNo}: จำนวนคำสั่งในบล็อกเกิน ${MAX_OPS} ขั้นตอน`};
      stack[stack.length - 1].isElse = true;
      continue;
    }

    if(sl.startsWith("elif ") && s.endsWith(":")){
      while(stack.length && stack[stack.length - 1].indent > indent) stack.pop();
      if(!stack.length || stack[stack.length - 1].indent !== indent || stack[stack.length - 1].isElse || stack[stack.length - 1].isWhile || stack.length >= 12){
        return {ok:false, bytes, err:`บรรทัด ${lineNo}: 'elif' ไม่มี 'if' ที่ย่อหน้าตรงกัน`};
      }
      const cErr = parseCondJS(s.slice(5, -1), lineNo);
      if(cErr) return {ok:false, bytes, err:cErr};
      counts[cur] += 2;
      if(counts[cur] > MAX_OPS) return {ok:false, bytes, err:`บรรทัด ${lineNo}: จำนวนคำสั่งในบล็อกเกิน ${MAX_OPS} ขั้นตอน`};
      continue;
    }

    while(stack.length && stack[stack.length - 1].indent >= indent) stack.pop();

    if(sl.startsWith("if ") && s.endsWith(":")){
      if(stack.length >= 12) return {ok:false, bytes, err:`บรรทัด ${lineNo}: ซ้อนบล็อกลึกเกิน 12 ชั้น`};
      const cErr = parseCondJS(s.slice(3, -1), lineNo);
      if(cErr) return {ok:false, bytes, err:cErr};
      counts[cur] += 1;
      if(counts[cur] > MAX_OPS) return {ok:false, bytes, err:`บรรทัด ${lineNo}: จำนวนคำสั่งในบล็อกเกิน ${MAX_OPS} ขั้นตอน`};
      stack.push({indent, isElse:false, isWhile:false});
      continue;
    }

    if(sl.startsWith("while ") && s.endsWith(":")){
      if(stack.length >= 12) return {ok:false, bytes, err:`บรรทัด ${lineNo}: ซ้อนบล็อกลึกเกิน 12 ชั้น`};
      const cErr = parseCondJS(s.slice(6, -1), lineNo);
      if(cErr) return {ok:false, bytes, err:cErr};
      counts[cur] += 2;
      hasDelay = true;
      if(counts[cur] > MAX_OPS) return {ok:false, bytes, err:`บรรทัด ${lineNo}: จำนวนคำสั่งในบล็อกเกิน ${MAX_OPS} ขั้นตอน`};
      stack.push({indent, isElse:false, isWhile:true});
      continue;
    }

    if(sl === "break" || sl === "continue"){
      if(!stack.some(f => f.isWhile)){
        return {ok:false, bytes, err:`บรรทัด ${lineNo}: '${sl}' ต้องอยู่ภายในลูป while เท่านั้น`};
      }
      counts[cur] += 1;
      if(counts[cur] > MAX_OPS) return {ok:false, bytes, err:`บรรทัด ${lineNo}: จำนวนคำสั่งในบล็อกเกิน ${MAX_OPS} ขั้นตอน`};
      continue;
    }

    if(/^print(\s|$)/i.test(sl)){
      const pErr = validatePrintJS(s, lineNo);
      if(pErr) return {ok:false, bytes, err:pErr};
      counts[cur] += 1;
      if(counts[cur] > MAX_OPS) return {ok:false, bytes, err:`บรรทัด ${lineNo}: จำนวนคำสั่งในบล็อกเกิน ${MAX_OPS} ขั้นตอน`};
      continue;
    }

    if(s.includes("=")){
      const aRes = validateAssignJS(s, lineNo);
      if(aRes.err) return {ok:false, bytes, err:aRes.err};
      counts[cur] += aRes.ops;
      if(counts[cur] > MAX_OPS) return {ok:false, bytes, err:`บรรทัด ${lineNo}: จำนวนคำสั่งในบล็อกเกิน ${MAX_OPS} ขั้นตอน`};
      continue;
    }

    const parts = s.split(/\s+/);
    const cmd = parts[0].toLowerCase();
    if((cmd === "press" || cmd === "release") && parts.length === 2){
      if(!resolveKeyJS(parts[1])) return {ok:false, bytes, err:`บรรทัด ${lineNo}: ไม่รู้จักชื่อปุ่ม '${parts[1]}'`};
      counts[cur] += 1;
    } else if((cmd === "delay" || cmd === "wait" || cmd === "sleep") && parts.length === 2){
      if(!/^\d+$/.test(parts[1]) || parseInt(parts[1],10) > 10000){
        return {ok:false, bytes, err:`บรรทัด ${lineNo}: ค่า delay ต้องอยู่ระหว่าง 0..10000 ms`};
      }
      counts[cur] += 1;
      hasDelay = true;
    } else if(cmd === "mouse_move" && parts.length === 3){
      const dx = Number(parts[1]), dy = Number(parts[2]);
      if(!/^-?\d+$/.test(parts[1]) || !/^-?\d+$/.test(parts[2]) || dx < -127 || dx > 127 || dy < -127 || dy > 127){
        return {ok:false, bytes, err:`บรรทัด ${lineNo}: ค่า mouse_move dx dy ต้องเป็นจำนวนเต็มในช่วง -127..127`};
      }
      counts[cur] += 1;
    } else if(cmd === "mouse_wheel" && parts.length === 2){
      const w = Number(parts[1]);
      if(!/^-?\d+$/.test(parts[1]) || w < -127 || w > 127){
        return {ok:false, bytes, err:`บรรทัด ${lineNo}: ค่า mouse_wheel ต้องเป็นจำนวนเต็มในช่วง -127..127`};
      }
      counts[cur] += 1;
    } else if(cmd === "mouse_dpi" && parts.length === 2){
      if(/^-?\d+$/.test(parts[1])){
        const p = Number(parts[1]);
        if(p < 10 || p > 500){
          return {ok:false, bytes, err:`บรรทัด ${lineNo}: ค่า mouse_dpi ต้องอยู่ระหว่าง 10..500 (%)`};
        }
      } else if(!IDENT_RE.test(parts[1])){
        return {ok:false, bytes, err:`บรรทัด ${lineNo}: ค่า mouse_dpi \x27${parts[1]}\x27 ต้องเป็นตัวเลข 10..500 หรือชื่อตัวแปร`};
      }
      counts[cur] += 1;
    } else if((cmd === "dpi_next" || cmd === "dpi_prev") && parts.length === 1){
      counts[cur] += 1;
    } else {
      return {ok:false, bytes, err:`บรรทัด ${lineNo}: ไม่รู้จักคำสั่ง '${s}'`};
    }

    if(counts[cur] > MAX_OPS){
      return {ok:false, bytes, err:`บรรทัด ${lineNo}: จำนวนคำสั่งใน on_${cur} เกิน ${MAX_OPS} ขั้นตอน`};
    }
  }

  return {ok:true, bytes, counts, hasDelay};
}

/* Modal Editor */
const editorEl = document.getElementById("scriptEditor");
const lineNumsEl = document.getElementById("lineNums");

function smartDefaultOppKey(name){
  const pairs = {
    A:"D", D:"A", W:"S", S:"W", Left:"Right", Right:"Left", Up:"Down", Down:"Up",
    M_Left:"M_Right", M_Right:"M_Left", M_Back:"M_Forward", M_Forward:"M_Back"
  };
  return pairs[name] || (name === "A" ? "D" : "A");
}

function openEditorModal(kObj){
  clearAllLiveDown();
  modalKey = kObj;
  document.getElementById("modalTitle").textContent = `แก้ไขสคริปต์ปุ่ม ${kObj.name} (HID 0x${kObj.hex})`;
  document.getElementById("pairKeySelect").value = smartDefaultOppKey(kObj.name);
  const existing = findRuleByHex(kObj.hex);
  editorEl.value = existing ? existing.script : defaultScriptFor(kObj.name);
  document.getElementById("editorModal").classList.add("open");
  updateEditorDiagnostics();
  editorEl.focus();
}

function closeModal(){
  document.getElementById("editorModal").classList.remove("open");
  modalKey = null;
}

function updateEditorDiagnostics(){
  const val = editorEl.value;
  const lineCount = val.split("\n").length;
  let nums = "";
  for(let i = 1; i <= lineCount; i++) nums += i + "\n";
  lineNumsEl.textContent = nums;

  const res = validateKeyScriptJS(val);
  const bar = document.getElementById("diagBar");
  document.getElementById("byteCount").textContent = `${res.bytes} / ${MAX_BYTES} bytes`;
  if(res.ok){
    bar.className = "diag-bar valid";
    document.getElementById("diagMsg").textContent =
      `✅ ไวยากรณ์ถูกต้อง (init: ${res.counts.init}, press: ${res.counts.press}, release: ${res.counts.release} ops)`;
  } else {
    bar.className = "diag-bar invalid";
    document.getElementById("diagMsg").textContent = `❌ ${res.err}`;
  }
  return res;
}

editorEl.addEventListener("input", updateEditorDiagnostics);
editorEl.addEventListener("scroll", () => {
  lineNumsEl.scrollTop = editorEl.scrollTop;
});

editorEl.addEventListener("keydown", function(e){
  if(e.key === "Tab"){
    e.preventDefault();
    const s = this.selectionStart, end = this.selectionEnd;
    if(e.shiftKey){
      const before = this.value.slice(0, s);
      const lineStart = before.lastIndexOf("\n") + 1;
      if(this.value.slice(lineStart, lineStart + 4) === "    "){
        this.value = this.value.slice(0, lineStart) + this.value.slice(lineStart + 4);
        this.selectionStart = Math.max(lineStart, s - 4);
        this.selectionEnd = Math.max(lineStart, end - 4);
      }
    } else {
      this.value = this.value.slice(0, s) + "    " + this.value.slice(end);
      this.selectionStart = this.selectionEnd = s + 4;
    }
    updateEditorDiagnostics();
  } else if(e.key === "Enter"){
    e.preventDefault();
    const s = this.selectionStart, end = this.selectionEnd;
    const before = this.value.slice(0, s);
    const lineStart = before.lastIndexOf("\n") + 1;
    const curLine = before.slice(lineStart);
    const matchIndent = curLine.match(/^[ ]*/)[0];
    const trimmed = curLine.replace(/(#|\/\/).*$/, "").trimEnd();
    const extra = trimmed.endsWith(":") ? "    " : "";
    const ins = "\n" + matchIndent + extra;
    this.value = this.value.slice(0, s) + ins + this.value.slice(end);
    this.selectionStart = this.selectionEnd = s + ins.length;
    updateEditorDiagnostics();
  }
});

function applyTemplate(kind){
  if(!modalKey) return;
  const k = modalKey.name;
  const opp = document.getElementById("pairKeySelect").value || "D";
  const isWheel = (k === "WheelUp" || k === "WheelDown");

  if(kind === "default"){
    editorEl.value = defaultScriptFor(k);
  } else if(kind === "socd"){
    editorEl.value =
`on_press:
    if is_virt_down(${opp}):
        release ${opp}
        press ${k}
    else:
        press ${k}

on_release:
    release ${k}
    if is_phys_down(${opp}):
        press ${opp}`;
  } else if(kind === "turbo"){
    const tapTarget = isWheel ? "M_Left" : k;
    editorEl.value =
`on_press:
    while is_phys_down(${tapTarget}):
        press ${tapTarget}
        delay 15
        release ${tapTarget}
        delay 25

on_release:
    release ${tapTarget}`;
  } else if(kind === "recoil"){
    const holdBtn = isWheel ? "M_Left" : k;
    editorEl.value =
`# ดึงเมาส์ลงอัตโนมัติขณะกดค้างเมื่อคลิกขวาซูม (M_Right) ค้างอยู่ด้วย
on_press:
    press ${holdBtn}
    while is_phys_down(${holdBtn}):
        if is_phys_down(M_Right):
            mouse_move 0 3
        delay 20

on_release:
    release ${holdBtn}`;
  } else if(kind === "sniper"){
    editorEl.value =
`# โหมด Sniper: กดปุ่มนี้ค้างเพื่อลดความไวเมาส์เหลือ 40% พอปล่อยปุ่มกลับเป็น 100%
on_press:
    mouse_dpi 40
    print "Sniper DPI: 40%"

on_release:
    mouse_dpi 100
    print "Normal DPI: 100%"`;
  } else if(kind === "dpi_cycle"){
    editorEl.value =
`# กดเพื่อวนเปลี่ยนระดับ DPI Stage ถัดไป (แสดงค่า DPI ออก Live Console)
on_press:
    dpi_next`;
  } else if(kind === "counter"){
    const target = isWheel ? "A" : k;
    editorEl.value =
`i = 0

on_press:
    i = 0
    while is_phys_down(${target}):
        press ${target}
        delay 10
        release ${target}
        delay 10
        i = i + 1
        print "count:" i
        if i > 10:
            break

on_release:
    release ${target}`;
  } else if(kind === "combo"){
    editorEl.value =
`on_press:
    press LCtrl
    press C
    delay 15
    release C
    release LCtrl`;
  }
  updateEditorDiagnostics();
}

function insertSnippet(text){
  const s = editorEl.selectionStart, end = editorEl.selectionEnd;
  editorEl.value = editorEl.value.slice(0, s) + text + editorEl.value.slice(end);
  editorEl.selectionStart = editorEl.selectionEnd = s + text.length;
  editorEl.focus();
  updateEditorDiagnostics();
}

function insertSelectedKeyName(){
  const name = document.getElementById("insertKeySelect").value;
  insertSnippet(name);
}

function upsertRuleInMemory(kObj, scriptText){
  const idx = rules.findIndex(r => (r.trigger || "").toUpperCase() === kObj.hex);
  const candidate = rules.slice();
  const entry = {trigger: kObj.hex, key: kObj.name, script: scriptText};
  if(idx >= 0){
    candidate[idx] = entry;
  } else {
    if(candidate.length >= MAX_RULES){
      alert(`ตั้งค่าสคริปต์คัสตอมได้สูงสุด ${MAX_RULES} ปุ่มครับ กรุณาคลิกขวา Reset ปุ่มที่ไม่ได้ใช้ก่อน`);
      return false;
    }
    candidate.push(entry);
  }
  const bytes = computeSerializedBytes(candidate);
  if(bytes > MAX_NVS_BYTES){
    alert(`ขนาดข้อมูลรวม (${bytes} B) เกินความจุ NVS สูงสุด (${MAX_NVS_BYTES} B) กรุณาย่อสคริปต์บางปุ่มลงครับ`);
    return false;
  }
  rules = candidate;
  return true;
}

function removeRuleInMemory(hex){
  rules = rules.filter(r => (r.trigger || "").toUpperCase() !== hex.toUpperCase());
}

function resetCurrentModalKey(){
  if(!modalKey) return;
  const kName = modalKey.name;
  removeRuleInMemory(modalKey.hex);
  markDirty(true);
  refreshUI();
  closeModal();
  showBanner(`รีเซ็ตปุ่ม ${kName} กลับเป็นค่าเริ่มต้นแล้ว (กด บันทึกลงบอร์ด เพื่อบันทึกถาวร)`, false);
}

function applyModalScript(saveNow){
  if(!modalKey) return;
  const res = updateEditorDiagnostics();
  if(!res.ok){
    alert("กรุณาแก้ไขข้อผิดพลาดของสคริปต์ก่อนครับ:\n" + res.err);
    return;
  }
  if(!upsertRuleInMemory(modalKey, editorEl.value)) return;
  const kName = modalKey.name;
  markDirty(true);
  refreshUI();
  closeModal();
  if(saveNow){
    saveAllToESP();
  } else {
    showBanner(`อัปเดตสคริปต์ปุ่ม ${kName} บนหน้าเว็บแล้ว (อย่าลืมกด บันทึกลงบอร์ด)`, false);
  }
}

function clearAllRules(){
  if(!rules.length) return;
  if(!confirm("ต้องการล้างสคริปต์คัสตอมทั้งหมดกลับเป็นค่าเริ่มต้นใช่หรือไม่?")) return;
  rules = [];
  markDirty(true);
  refreshUI();
  showBanner("ล้างรายการสคริปต์บนหน้าเว็บแล้ว (กด บันทึกลงบอร์ด เพื่อยืนยันลง NVS)", false);
}

function saveAllToESP(){
  const used = computeSerializedBytes(rules);
  if(used > MAX_NVS_BYTES){
    showBanner(`บันทึกไม่ได้: ขนาด JSON รวม (${used} B) เกินเพดาน NVS (${MAX_NVS_BYTES} B)`, true);
    return;
  }
  fetch("/api/save", {
    method:"POST",
    headers:{"Content-Type":"application/json"},
    body: JSON.stringify(rules)
  })
  .then(async r => {
    const t = await r.text();
    if(!r.ok) throw new Error(t || "Save failed");
    return t;
  })
  .then(() => {
    markDirty(false);
    showBanner(`คอมไพล์และบันทึกสคริปต์ทั้ง ${rules.length} ปุ่มลง NVS Flash สำเร็จ!`, false);
    loadFromESP(true);
    pollBoardStatus(true);
    consoleIdleStreak = 0;
    scheduleNextLogPoll(150);
  })
  .catch(err => {
    showBanner("บันทึกลงบอร์ดไม่สำเร็จ: " + err.message, true);
  });
}

function loadFromESP(silent){
  if(typeof loadDpiFromESP === "function") loadDpiFromESP();
  fetch("/api/get")
  .then(r => r.json())
  .then(data => {
    rules = Array.isArray(data) ? data : [];
    markDirty(false);
    refreshUI();
    if(!silent) showBanner(`โหลดข้อมูลสคริปต์จากบอร์ดเรียบร้อย (${rules.length} ปุ่ม)`, false);
  })
  .catch(err => {
    showBanner("ไม่สามารถโหลดข้อมูลจากบอร์ดได้: " + err.message, true);
  });
}

let statusInFlight = false;
let statusPollTimer = null;

function scheduleStatusPoll(delayMs){
  clearTimeout(statusPollTimer);
  if(document.hidden) return;
  const nextMs = typeof delayMs === "number"
    ? delayMs
    : (document.hasFocus() ? 6000 : 15000);
  statusPollTimer = setTimeout(() => pollBoardStatus(false), nextMs);
}

function pollBoardStatus(forceNow = true){
  if(!forceNow && document.hidden) return;
  if(statusInFlight) return;
  statusInFlight = true;
  fetch("/api/status", {keepalive: true})
  .then(r => r.json())
  .then(st => {
    const blePill = document.getElementById("blePill");
    const bleText = document.getElementById("bleText");
    if(st.ble_connected){
      blePill.classList.add("online");
      bleText.textContent = "BLE HID: เชื่อมต่อแล้ว";
    } else {
      blePill.classList.remove("online");
      bleText.textContent = "BLE HID: รอการเชื่อมต่อ";
    }
    if(typeof st.free_heap === "number"){
      document.getElementById("ramPill").textContent = `Free RAM: ${(st.free_heap / 1024).toFixed(1)} KB`;
    }
    syncDpiStateFromBackend(st);
  })
  .catch(() => {})
  .finally(() => {
    statusInFlight = false;
    scheduleStatusPoll();
  });
}

/* Live Script Print Console — Adaptive Radio-Friendly Polling */
let consoleLastSeq = 0;
let consolePaused = false;
let consoleInFlight = false;
let consolePollTimer = null;
let consoleIdleStreak = 0;

function hasAnyPrintRule(){
  return rules.some(r => /(^|\s)(print|dpi_next|dpi_prev)(\s|$)/im.test(r.script || ""));
}

function scheduleNextLogPoll(delayMs){
  clearTimeout(consolePollTimer);
  if(consolePaused || document.hidden) return;
  // หากไม่มีสคริปต์ปุ่มใดใช้คำสั่ง print(...) เลย ให้พักการยิง /api/logs เพื่อคืนคลื่น 2.4GHz ให้เมาส์ BLE 100%
  if(!hasAnyPrintRule()){
    consolePollTimer = setTimeout(pollScriptLogs, 3000);
    return;
  }
  let wait = delayMs;
  if(typeof wait !== "number"){
    if(!document.hasFocus()){
      // เมื่อสลับหน้าต่างไปเล่นเกม/ใช้งานโปรแกรมอื่น ผ่อนจังหวะลงไม่ให้กวนเมาส์
      wait = consoleIdleStreak > 3 ? 2000 : 800;
    } else if(consoleIdleStreak === 0){
      wait = 320;
    } else if(consoleIdleStreak < 6){
      wait = 750;
    } else {
      wait = 1500;
    }
  }
  consolePollTimer = setTimeout(pollScriptLogs, wait);
}

function toggleConsolePolling(){
  consolePaused = !consolePaused;
  const btn = document.getElementById("btnConsoleToggle");
  btn.textContent = consolePaused ? "▶️ Resume" : "⏸️ Pause";
  if(!consolePaused){
    consoleIdleStreak = 0;
    scheduleNextLogPoll(80);
  } else {
    clearTimeout(consolePollTimer);
  }
}

function clearScriptConsole(){
  const out = document.getElementById("consoleOutput");
  out.innerHTML = `<div class="console-empty">ล้างหน้าจอ Console แล้ว</div>`;
  fetch("/api/logs/clear", {method:"POST", keepalive: true}).catch(()=>{});
}

function pollScriptLogs(){
  clearTimeout(consolePollTimer);
  if(consolePaused || document.hidden) return;
  if(!hasAnyPrintRule()){
    scheduleNextLogPoll(3000);
    return;
  }
  if(consoleInFlight){
    scheduleNextLogPoll(500);
    return;
  }
  consoleInFlight = true;
  fetch(`/api/logs?since=${consoleLastSeq}`, {keepalive: true})
  .then(r => r.json())
  .then(data => {
    if(typeof data.last_seq === "number" && data.last_seq < consoleLastSeq){
      consoleLastSeq = 0;
    }
    const logs = Array.isArray(data.logs) ? data.logs : [];
    if(logs.length){
      consoleIdleStreak = 0;
      const out = document.getElementById("consoleOutput");
      const emptyEl = out.querySelector(".console-empty");
      if(emptyEl) emptyEl.remove();
      const frag = document.createDocumentFragment();
      logs.forEach(it => {
        const row = document.createElement("div");
        row.className = "console-line";
        const sec = (Number(it.ts || 0) / 1000).toFixed(3);
        row.innerHTML = `<span class="console-ts">[${sec}s]</span><span class="console-key">[${escapeHtml(it.key || "?")}]</span><span class="console-msg">${escapeHtml(it.msg || "")}</span>`;
        frag.appendChild(row);
        if(it.seq > consoleLastSeq) consoleLastSeq = it.seq;
      });
      out.appendChild(frag);
      while(out.children.length > 200){
        out.removeChild(out.firstChild);
      }
      out.scrollTop = out.scrollHeight;
    } else {
      consoleIdleStreak = Math.min(20, consoleIdleStreak + 1);
    }
  })
  .catch(() => {
    consoleIdleStreak = Math.min(20, consoleIdleStreak + 2);
  })
  .finally(() => {
    consoleInFlight = false;
    scheduleNextLogPoll();
  });
}

document.addEventListener("visibilitychange", () => {
  if(!document.hidden){
    consoleIdleStreak = 0;
    pollBoardStatus(true);
    scheduleNextLogPoll(150);
  } else {
    clearTimeout(statusPollTimer);
    clearTimeout(consolePollTimer);
  }
});

window.addEventListener("focus", () => {
  consoleIdleStreak = 0;
  scheduleStatusPoll(800);
  scheduleNextLogPoll(200);
});

buildKeyboardDOM();
refreshUI();
loadFromESP(true);
pollBoardStatus(true);
scheduleNextLogPoll(600);

/* ================= UART Serial COM Port Control ================= */
let serialConnected = false;

function updateSerialUI(connected, portName){
  serialConnected = Boolean(connected);
  const pill = document.getElementById("serialPill");
  const txt = document.getElementById("serialText");
  const btnConn = document.getElementById("btnSerialConnect");
  const btnDisc = document.getElementById("btnSerialDisconnect");
  if(serialConnected){
    pill.classList.add("online");
    txt.textContent = `UART: เชื่อมต่อแล้ว (${portName || "COM"})`;
    btnConn.disabled = true;
    btnDisc.disabled = false;
  } else {
    pill.classList.remove("online");
    txt.textContent = "UART: ปลดพอร์ตแล้ว (พร้อม Flash)";
    btnConn.disabled = false;
    btnDisc.disabled = true;
    document.getElementById("blePill").classList.remove("online");
    document.getElementById("bleText").textContent = "BLE: รอเชื่อมต่อ UART";
  }
}

async function refreshComPorts(){
  try {
    const r = await fetch("/api/serial/ports");
    const data = await r.json();
    const sel = document.getElementById("comPortSelect");
    const prev = sel.value;
    sel.innerHTML = "";
    (data.ports || []).forEach(p => {
      sel.add(new Option(`${p.device} — ${p.description}`, p.device));
    });
    if(!sel.options.length) sel.add(new Option("(ไม่พบพอร์ต COM)", ""));
    if(data.port) sel.value = data.port;
    else if(prev) sel.value = prev;
    updateSerialUI(data.connected, data.port);
  } catch(e){
    showBanner("อ่านรายชื่อพอร์ต COM ไม่สำเร็จ: " + e.message, true);
  }
}

async function connectSerialPort(){
  const port = document.getElementById("comPortSelect").value;
  if(!port){ showBanner("กรุณาเลือกพอร์ต COM ก่อนเชื่อมต่อ", true); return; }
  try {
    const r = await fetch("/api/serial/connect", {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify({port})
    });
    const data = await r.json();
    if(!r.ok || !data.ok) throw new Error(data.err || "Connect failed");
    updateSerialUI(true, port);
    showBanner(`เชื่อมต่อพอร์ต ${port} สำเร็จ (dtr=False, rts=False — บอร์ดไม่รีเซ็ต)`, false);
    loadFromESP(true);
    pollBoardStatus(true);
    scheduleNextLogPoll(200);
  } catch(e){
    showBanner("เชื่อมต่อพอร์ต COM ไม่สำเร็จ: " + e.message, true);
  }
}

async function disconnectSerialPort(){
  try {
    await fetch("/api/serial/disconnect", {method: "POST"});
    updateSerialUI(false, null);
    showBanner("ปลดพอร์ต COM เรียบร้อยแล้ว — สามารถรัน python run_build_flash.py ได้ทันที", false);
  } catch(e){
    showBanner("ปลดพอร์ตไม่สำเร็จ: " + e.message, true);
  }
}

refreshComPorts();
/* ================= Mouse DPI & Sub-Pixel Sensitivity Controller ================= */
let dpiState = {
  base_dpi: 1600,
  scale_pct: 100,
  active_stage: 2,
  stages: [50, 75, 100, 150, 200]
};
let dpiEditingBusy = false;

function clampDpiPctJS(v){
  const n = Math.round(Number(v) || 100);
  return Math.max(10, Math.min(500, n));
}

function calcEffectiveDpi(base, pct){
  return Math.round((Number(base || 1600) * Number(pct || 100)) / 100);
}

function renderDpiUI(){
  const baseEl = document.getElementById("dpiBaseInput");
  const sliderEl = document.getElementById("dpiScaleSlider");
  const numEl = document.getElementById("dpiScaleInput");
  const effEl = document.getElementById("dpiEffectiveLabel");
  const badgeEl = document.getElementById("dpiScaleBadge");
  const pillEl = document.getElementById("dpiPill");
  const cardEl = document.getElementById("mouseCardDpi");
  const stageBox = document.getElementById("dpiStageButtons");
  if(!effEl) return;

  const eff = calcEffectiveDpi(dpiState.base_dpi, dpiState.scale_pct);
  const mult = (dpiState.scale_pct / 100).toFixed(2);

  if(baseEl && document.activeElement !== baseEl) baseEl.value = String(dpiState.base_dpi);
  if(sliderEl && document.activeElement !== sliderEl){
    sliderEl.value = String(Math.max(10, Math.min(300, dpiState.scale_pct)));
  }
  if(numEl && document.activeElement !== numEl) numEl.value = String(dpiState.scale_pct);

  effEl.textContent = `${eff} DPI`;
  if(badgeEl) badgeEl.textContent = `${dpiState.scale_pct}% (${mult}x)`;
  if(pillEl) pillEl.textContent = `🖱️ DPI: ${eff} (${dpiState.scale_pct}%)`;
  if(cardEl) cardEl.textContent = `${eff} DPI`;

  if(stageBox){
    stageBox.innerHTML = "";
    dpiState.stages.forEach((pct, idx) => {
      const stEff = calcEffectiveDpi(dpiState.base_dpi, pct);
      const btn = document.createElement("button");
      const isAct = (dpiState.scale_pct === pct);
      btn.className = "dpi-stage-btn" + (isAct ? " active" : "");
      btn.textContent = `S${idx + 1}: ${stEff} (${pct}%)`;
      btn.onclick = () => selectDpiStage(idx);
      stageBox.appendChild(btn);
    });
  }
}

function syncDpiStateFromBackend(d){
  if(!d || typeof d.dpi_scale_pct !== "number" || dpiEditingBusy) return;
  dpiState.scale_pct = clampDpiPctJS(d.dpi_scale_pct);
  if(typeof d.base_dpi === "number" && d.base_dpi >= 100) dpiState.base_dpi = d.base_dpi;
  if(Array.isArray(d.stages) && d.stages.length >= 1) dpiState.stages = d.stages.map(clampDpiPctJS);
  if(typeof d.active_stage === "number") dpiState.active_stage = d.active_stage;
  renderDpiUI();
}

function onDpiBaseChange(){
  const el = document.getElementById("dpiBaseInput");
  dpiState.base_dpi = Math.max(100, Math.min(32000, Math.round(Number(el.value) || 1600)));
  el.value = String(dpiState.base_dpi);
  renderDpiUI();
}

function onDpiSliderInput(val){
  dpiState.scale_pct = clampDpiPctJS(val);
  const numEl = document.getElementById("dpiScaleInput");
  if(numEl) numEl.value = String(dpiState.scale_pct);
  renderDpiUI();
}

function onDpiNumberChange(val){
  dpiState.scale_pct = clampDpiPctJS(val);
  renderDpiUI();
}

function selectDpiStage(idx){
  if(idx < 0 || idx >= dpiState.stages.length) return;
  dpiState.active_stage = idx;
  dpiState.scale_pct = clampDpiPctJS(dpiState.stages[idx]);
  renderDpiUI();
  applyDpiConfig(true);
}

function editDpiStagesPrompt(){
  const raw = prompt("กำหนดค่าความไว % ของแต่ละ Stage (1–5 ระดับ คั่นด้วย , ช่วง 10..500):", dpiState.stages.join(", "));
  if(raw === null) return;
  const parts = raw.split(",").map(s => s.trim()).filter(Boolean);
  if(parts.length < 1 || parts.length > 5){
    alert("กรุณาระบุจำนวนระดับระหว่าง 1 ถึง 5 ค่าครับ");
    return;
  }
  const parsed = [];
  for(const p of parts){
    const n = Number(p);
    if(!Number.isFinite(n) || n < 10 || n > 500){
      alert(`ค่า '${p}' ไม่ถูกต้อง (ต้องเป็นตัวเลข 10..500)`);
      return;
    }
    parsed.push(Math.round(n));
  }
  dpiState.stages = parsed;
  if(dpiState.active_stage >= parsed.length) dpiState.active_stage = 0;
  dpiState.scale_pct = parsed[dpiState.active_stage];
  renderDpiUI();
  applyDpiConfig(true);
}

async function loadDpiFromESP(){
  try {
    const r = await fetch("/api/dpi");
    if(!r.ok) return;
    const data = await r.json();
    if(data && data.ok) syncDpiStateFromBackend(data);
  } catch(_e){}
}

async function applyDpiConfig(saveToNvs){
  dpiEditingBusy = true;
  try {
    const r = await fetch("/api/dpi", {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify({
        base_dpi: dpiState.base_dpi,
        scale_pct: dpiState.scale_pct,
        stages: dpiState.stages,
        active_stage: dpiState.active_stage,
        save: Boolean(saveToNvs)
      })
    });
    const data = await r.json();
    if(!r.ok || !data.ok) throw new Error((data && data.err) || "ตั้งค่า DPI ไม่สำเร็จ");
    dpiEditingBusy = false;
    syncDpiStateFromBackend(data);
    const eff = calcEffectiveDpi(dpiState.base_dpi, dpiState.scale_pct);
    showBanner(
      saveToNvs
        ? `บันทึกค่า DPI ลงบอร์ดสำเร็จ: ${eff} DPI (${dpiState.scale_pct}%)`
        : `อัปเดตความไวเมาส์สดแล้ว: ${eff} DPI (${dpiState.scale_pct}% — ยังไม่บันทึกลง Flash)`,
      false
    );
  } catch(err){
    dpiEditingBusy = false;
    showBanner("ตั้งค่า DPI ไม่สำเร็จ: " + err.message, true);
  }
}

renderDpiUI();
loadDpiFromESP();
