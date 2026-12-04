/* ============================================================
   SCS·01 — Sphero Control Station
   Operator console front-end logic
   ============================================================ */

const $ = (sel) => document.querySelector(sel);
const $$ = (sel) => document.querySelectorAll(sel);

// Escape a string for safe interpolation into innerHTML (XSS guard for unit
// names rendered into markup). Mirrors the local `safe` in unitTile.
const safeHtml = (str) => String(str).replace(/[<>&"]/g, (c) => ({ '<': '&lt;', '>': '&gt;', '&': '&amp;', '"': '&quot;' }[c]));

// Known Sphero roster shown as selectable checkboxes in the DEPLOY modal.
// Edit this list to change which callsigns the picker offers. Names use the
// SB-XXXX form the deploy endpoint (/api/spheros/batch) expects.
const KNOWN_SPHEROS = [
    'SB-3AAC', 'SB-BBBE', 'SB-1F69', 'SB-3660',
    'SB-E531', 'SB-1FA8', 'SB-5B47', 'SB-418F',
    'SB-DADB', 'SB-AAAD', 'SB-33E3', 'SB-E12C',
];

// Scan picker: a robot off the charger at or above this battery % is listed
// under AVAILABLE; below it, under NEEDS CHARGING.
const BATTERY_AVAILABLE_PCT = 40;

// NEARBY section for one scanned robot, from its battery fields (see
// /api/scan and /api/scan/battery). 'pending' only while the sweep runs; a
// robot it never read (cancelled, or no sweep) is 'unknown'.
const scanBatteryGroup = (r, sweepRunning) => {
    if (r.battery_status === 'pending' || r.battery_status === 'reading') {
        return sweepRunning ? 'pending' : 'unknown';
    }
    if (r.charging === true || r.charger_state === 'charged') return 'charging';
    if (r.battery_pct == null) return 'unknown';
    return r.battery_pct < BATTERY_AVAILABLE_PCT ? 'low' : 'ready';
};

// NEARBY sections in display order (empty ones are not shown).
const SCAN_SECTIONS = [
    ['pending', 'READING BATTERY'],
    ['charging', 'CHARGING'],
    ['low', 'NEEDS CHARGING'],
    ['ready', 'AVAILABLE'],
    ['unknown', 'BATTERY UNKNOWN'],
];

// Per-type default parameters for the BROADCAST composer. Mirrors the
// per-instance forms' defaults; types absent here default to {} (operator
// fills the JSON manually).
const BROADCAST_DEFAULTS = {
    roll:    { heading: 0, speed: 100, duration: 0 },
    move_to: { x: 100, y: 100, speed: 100 },
    patrol:  { waypoints: [{ x: 50, y: 50 }, { x: 100, y: 50 }, { x: 100, y: 100 }], speed: 100, loop: false },
    circle:  { radius: 50, speed: 100, duration: 10, direction: 'ccw' },
    square:  { side_length: 100 },
    spin:    { duration: 5, speed: 120 },
    set_led: { red: 0, green: 128, blue: 255 },
    stop:    {},
    heading: { heading: 0 },
    speed:   { speed: 100 },
    matrix:  { pattern: 'smile', red: 255, green: 255, blue: 255 },
    led_sequence: {
        sequence: [
            { red: 255, green: 0, blue: 0 },
            { red: 0, green: 255, blue: 0 },
            { red: 0, green: 0, blue: 255 },
        ],
        interval: 1.0,
        loop: false,
    },
    matrix_sequence: {
        sequence: [
            { pattern: 'smile', red: 255, green: 255, blue: 0 },
            { pattern: 'heart', red: 255, green: 0, blue: 0 },
            { pattern: 'arrow', red: 0, green: 255, blue: 255 },
        ],
        interval: 2.0,
        loop: false,
    },
    collision: { action: 'start', mode: 'obstacle', sensitivity: 'HIGH' },
    reflect: { offset_min: -45, offset_max: 45, speed: 80 },
    custom: {
        commands: [
            { type: 'led', red: 0, green: 128, blue: 255, duration: 1.0 },
            { type: 'roll', heading: 90, speed: 100, duration: 2.0 },
            { type: 'stop', duration: 0.5 },
        ],
    },
};

// ============================================================
// Lane / task-class config (DATA-DRIVEN CORE)
// ------------------------------------------------------------
// A Sphero runs one OWNER task per actuator "lane" concurrently; two owners in
// one lane is a bundle the controller silently rejects. The visual builder
// derives ALL of its structure (columns, conflict rules, click-to-add homes)
// from the objects below, so reconciling with the controller-side taxonomy is a
// DATA edit only — no structural rewrite.
//
// SOURCE OF TRUTH for the final taxonomy is the parallel controller design. If
// the controller's lane names differ, rename the `id`s in LANES and the `lane`
// fields in TASK_CLASS to match; nothing else needs to change. (See the
// reconciliation note in plans/visual-lane-bundle-builder-*.md.)

// Lane definitions — ORDER here is the column order on the board.
const LANES = [
    { id: 'DRIVE',     label: 'DRIVE' },
    { id: 'AIM',       label: 'AIM' },        // heading modifier
    { id: 'THROTTLE',  label: 'THROTTLE' },   // speed modifier
    { id: 'LED_MAIN',  label: 'LED·MAIN' },
    { id: 'LED_FRONT', label: 'LED·FRONT' },
    { id: 'LED_BACK',  label: 'LED·BACK' },
    { id: 'MATRIX',    label: 'MATRIX' },
    { id: 'CONFIG',    label: 'CONFIG' },
];

// set_led's home lane depends on its `led_type` param.
const LED_LANE_BY_TYPE = { main: 'LED_MAIN', front: 'LED_FRONT', back: 'LED_BACK' };

// Per-type class.
//   role: 'owner' (one per lane → conflicts when doubled) | 'modifier' (never
//         conflicts, always addable, applies live).
//   lane: the card's HOME lane (click-to-add target; the only lane an owner
//         accepts). Modifiers whose lane depends on a param define `laneFor`.
const TASK_CLASS = {
    // ---- DRIVE owners ----
    roll:         { role: 'owner', lane: 'DRIVE' },
    move_to:      { role: 'owner', lane: 'DRIVE' },
    patrol:       { role: 'owner', lane: 'DRIVE' },
    square:       { role: 'owner', lane: 'DRIVE' },
    circle:       { role: 'owner', lane: 'DRIVE' },
    spin:         { role: 'owner', lane: 'DRIVE' },
    reflect:      { role: 'owner', lane: 'DRIVE' },
    // ---- LED / MATRIX owners ----
    led_sequence:    { role: 'owner', lane: 'LED_MAIN' },
    matrix_sequence: { role: 'owner', lane: 'MATRIX' },
    // ---- exclusive owners (occupy ALL lanes — any other owner conflicts) ----
    custom:       { role: 'owner', lane: '*' },
    jumping_bean: { role: 'owner', lane: '*' },
    // ---- modifiers (never conflict) ----
    heading: { role: 'modifier', lane: 'AIM' },
    speed:   { role: 'modifier', lane: 'THROTTLE' },
    set_led: { role: 'modifier', lane: 'LED_MAIN', laneFor: (t) => LED_LANE_BY_TYPE[t?.parameters?.led_type] || 'LED_MAIN' },
    matrix:  { role: 'modifier', lane: 'MATRIX' },
    collision:{ role: 'modifier', lane: 'CONFIG' },
};

// Unknown / reclassed types degrade to a non-conflicting CONFIG modifier so the
// board never crashes if the controller adds a type the front-end hasn't met.
const DEFAULT_CLASS = { role: 'modifier', lane: 'CONFIG' };
const classOf = (type) => TASK_CLASS[type] || DEFAULT_CLASS;
// Resolve a task's effective lane id ('*' = exclusive, occupies every lane).
const laneFor = (task) => {
    const cls = classOf(task && task.task_type);
    return cls.laneFor ? cls.laneFor(task) : cls.lane;
};

// Compact inline param editors per card. Format: [key, kind] where kind is
// '#' (number) | 'txt' (text) | 'sel:a,b,c' (select). Params not listed here
// are still editable via the card's "{…}" JSON popover or the advanced JSON view.
const CARD_FIELDS = {
    roll:    [['heading', '#'], ['speed', '#'], ['duration', '#']],
    move_to: [['x', '#'], ['y', '#'], ['speed', '#']],
    circle:  [['radius', '#'], ['speed', '#'], ['duration', '#']],
    spin:    [['duration', '#'], ['speed', '#']],
    heading: [['heading', '#']],
    speed:   [['speed', '#']],
    set_led: [['led_type', 'sel:main,front,back'], ['red', '#'], ['green', '#'], ['blue', '#']],
    matrix:  [['pattern', 'txt'], ['red', '#'], ['green', '#'], ['blue', '#']],
};

// Defaults for the two exclusive owners that have no BROADCAST_DEFAULTS entry.
BROADCAST_DEFAULTS.jumping_bean = BROADCAST_DEFAULTS.jumping_bean || {};

// Strip the non-serialized _uid before send / serialize (keep the wire clean).
const stripUid = ({ _uid, ...rest }) => rest;
let _uidSeq = 0;
const nextUid = () => `t${++_uidSeq}`;
const cloneParams = (p) => (typeof structuredClone === 'function'
    ? structuredClone(p)
    : JSON.parse(JSON.stringify(p ?? {})));

class ControlStation {
    constructor() {
        this.spheros = [];
        this.pendingDetach = null;
        this.pendingBatchDetach = null;
        this.selected = new Set();
        this.bootedAt = Date.now();
        this.linkOk = true;
        this.lastSyncAt = null;
        // Broadcast builder: single source of truth (wire-format array + _uid).
        this.bundle = [];
        // Follow/Evade (IR) formation state.
        this.irBroadcasters = new Set();          // names checked as broadcasters
        this.irRoles = {};                        // name -> {role, under}
        this._lastIrSig = '';                     // re-render guard (like fleet)
        this._syncing = false;     // guards JSON<->builder sync feedback loops
        this._paletteBuilt = false;
        this.init();
    }

    /* -------------------------------------------------------- init */
    init() {
        this.bindActions();
        this.startMissionClock();
        this.refresh();
        // Resume a batched deploy that is still running (survives reloads).
        this.resumeDeployJob();
        // Fleet polling — every 1s. /api/spheros answers in ~15 ms and a BLE
        // drop reaches it as an explicit 'reconnecting' state within ~0.2 s,
        // so a slower poll was the dominant term in how long a status change
        // took to show up.
        setInterval(() => this.refresh(), 1000);
    }

    bindActions() {
        $('#addSpheroBtn').addEventListener('click', () => {
            this.renderRoster();
            this.clearScan();
            this.loadScanGroups();
            this.openModal('addSpheroModal', 'spheroNamesInput');
            this.updateBatchSummary();
        });
        $('#refreshBtn').addEventListener('click', () => { this.refresh(); });

        // Deploy modal
        const confirmAdd = $('#confirmAddBtn');
        const cancelAdd = $('#cancelBtn');
        const namesInput = $('#spheroNamesInput');
        confirmAdd.addEventListener('click', () => {
            const names = this.collectDeployNames();
            if (!names.length) { this.toast('Select or enter at least one callsign.', 'error', 'DEPLOY'); return; }
            this.deploySpheros(names);
        });
        cancelAdd.addEventListener('click', () => this.closeModal('addSpheroModal'));
        namesInput.addEventListener('input', () => this.updateBatchSummary());
        $('#scanBtn').addEventListener('click', () => this.scanNearby());
        $('#scanToggleBtn').addEventListener('click', () => {
            const boxes = [...$$('#scanGrid input[type="checkbox"]')];
            const check = boxes.some((cb) => !cb.checked);
            boxes.forEach((cb) => {
                cb.checked = check;
                cb.closest('.roster__item').classList.toggle('roster__item--on', check);
            });
            this.updateScanCount();
        });
        $('#saveGroupBtn').addEventListener('click', () => this.saveScanGroup());
        $('#deployJobCancelBtn').addEventListener('click', () => this.cancelDeployJob());
        $('#deployJobReleaseBtn').addEventListener('click', () => this.releaseDeployJob());
        $('#releaseHeldBtn').addEventListener('click', () => this.releaseHeld());
        $('#deployJobCloseBtn').addEventListener('click', () => { $('#deployJobBar').hidden = true; });
        $('#addScannedBtn').addEventListener('click', async () => {
            const names = this.selectedScanNames();
            if (!names.length) return;
            await this.deploySpheros(names);
            this.clearScan();
        });

        // Detach modal
        $('#confirmRemoveBtn').addEventListener('click', () => {
            if (this.pendingBatchDetach) {
                const names = this.pendingBatchDetach;
                this.pendingBatchDetach = null;
                this.detachSpheros(names);
                this.closeModal('confirmRemoveModal');
            } else if (this.pendingDetach) {
                this.detachSphero(this.pendingDetach);
                this.closeModal('confirmRemoveModal');
            }
        });
        $('#cancelRemoveBtn').addEventListener('click', () => this.closeModal('confirmRemoveModal'));

        // Batch detach controls (fleet selection bar)
        $('#detachSelectedBtn').addEventListener('click', () => this.requestBatchDetach([...this.selected]));
        $('#detachAllBtn').addEventListener('click', () => this.requestBatchDetach(this.spheros.map((s) => s.name)));

        // Broadcast modal — visual lane builder
        $('#broadcastBtn').addEventListener('click', () => this.openBroadcast());
        $('#broadcastClearBtn').addEventListener('click', (e) => {
            // Button lives inside the <summary>; don't toggle the details panel.
            e.preventDefault();
            e.stopPropagation();
            this.clearBroadcastBundle();
        });
        // JSON is canonical-ward only on blur (not input) to avoid sync loops.
        $('#broadcastParams').addEventListener('blur', () => this.syncBundleFromJson());
        $('#confirmBroadcastBtn').addEventListener('click', () => this.sendBroadcast());

        // Follow/Evade (IR) formation
        $('#applyIrBtn').addEventListener('click', () => this.applyIrFormation());
        $('#stopIrBtn').addEventListener('click', () => this.stopAllIr());
        $('#cancelBroadcastBtn').addEventListener('click', () => this.closeModal('broadcastModal'));
        this.bindBuilderDnd();

        // Generic close-on-X / outside-click
        $$('.modal .close').forEach((btn) => {
            btn.addEventListener('click', (e) => {
                e.target.closest('.modal').classList.remove('show');
            });
        });
        $$('.modal').forEach((modal) => {
            modal.addEventListener('click', (e) => {
                if (e.target === modal) modal.classList.remove('show');
            });
        });

        // Esc closes any open modal
        document.addEventListener('keydown', (e) => {
            if (e.key === 'Escape') {
                $$('.modal.show').forEach((m) => m.classList.remove('show'));
            }
        });
    }

    /* -------------------------------------------------------- mission clock */
    startMissionClock() {
        const tick = () => {
            const elapsed = Math.floor((Date.now() - this.bootedAt) / 1000);
            const h = String(Math.floor(elapsed / 3600)).padStart(2, '0');
            const m = String(Math.floor((elapsed % 3600) / 60)).padStart(2, '0');
            const s = String(elapsed % 60).padStart(2, '0');
            $('#missionClock').textContent = `${h}:${m}:${s}`;
        };
        tick();
        setInterval(tick, 1000);
    }

    /* -------------------------------------------------------- fleet API */
    async refresh() {
        try {
            const r = await fetch('/api/spheros');
            const data = await r.json();
            this.linkUp();
            if (data.success) {
                const next = data.spheros || [];
                this.flagUnexpectedDrops(this.spheros, next);
                this.spheros = next;
                this.lastSyncAt = Date.now();
                this.renderFleet();
                this.updateTelemetry();
            }
        } catch (err) {
            this.linkDown();
            console.error('refresh error', err);
        }
    }

    // A unit that drops from 'running' to a non-running state while still
    // present in the listing died unexpectedly (BLE link loss / crash) — a
    // clean DETACH removes the unit from the listing entirely, so it never
    // trips this. There is no per-unit device_error channel into the
    // coordinator (instances emit it only to their own console clients), so
    // this liveness transition is the signal the operator gets centrally.
    flagUnexpectedDrops(prev, next) {
        if (!prev || !prev.length) return;
        const wasRunning = new Map(prev.map((s) => [s.name, s.status === 'running']));
        next.forEach((s) => {
            if (wasRunning.get(s.name) && s.status !== 'running' && s.status !== 'starting' && s.status !== 'connecting') {
                this.toast(`Unit ${s.name} link lost (${(s.status || 'down').toUpperCase()})`, 'error', 'LINK');
            }
        });
    }

    // Split a textarea blob into clean callsigns: one per line, trimmed,
    // blanks dropped, deduped preserving first-seen order (server is the
    // authoritative dup arbiter — this is just client-side tidy-up).
    parseCallsigns(text) {
        const seen = new Set();
        const out = [];
        (text || '').split('\n').forEach((line) => {
            const name = line.trim();
            if (name && !seen.has(name)) { seen.add(name); out.push(name); }
        });
        return out;
    }

    // Build the known-Sphero checkbox grid. Units already deployed are marked
    // and disabled so the picker can't re-queue them. Toggling refreshes the
    // batch summary count.
    renderRoster() {
        const grid = $('#rosterGrid');
        if (!grid) return;
        const deployed = new Set(this.spheros.map((s) => s.name));
        grid.innerHTML = KNOWN_SPHEROS.map((name) => {
            const isOn = deployed.has(name);
            const cls = `roster__item${isOn ? ' roster__item--on' : ''}`;
            const dis = isOn ? ' checked disabled' : '';
            return `<label class="${cls}">`
                + `<input type="checkbox" value="${safeHtml(name)}"${dis}>`
                + `<span>${safeHtml(name)}</span></label>`;
        }).join('');
        grid.querySelectorAll('input[type="checkbox"]').forEach((cb) => {
            cb.addEventListener('change', () => {
                cb.closest('.roster__item').classList.toggle('roster__item--on', cb.checked);
                this.updateBatchSummary();
            });
        });
    }

    // --- BLE scan (NEARBY section of the DEPLOY modal) ----------------------
    // GET /api/scan fans out to every worker; results are advertising units
    // not yet deployed. ADD SELECTED reuses deploySpheros (batch path).
    async scanNearby() {
        const btn = $('#scanBtn');
        if (btn.disabled) return;
        btn.disabled = true;
        $('#scanSection').setAttribute('aria-busy', 'true');
        $('#scanGlyph').classList.add('spin');
        $('#scanLabel').textContent = 'SCANNING…';
        $('#scanNotes').textContent = 'Scanning…';
        try {
            const r = await fetch('/api/scan?duration=4');
            const data = await r.json();
            if (!data.success) throw new Error(data.message || 'scan failed');
            this.renderScan(data);
        } catch (err) {
            this.clearScan();
            this.toast('Scan failed.', 'error', 'SCAN');
        } finally {
            btn.disabled = false;
            $('#scanSection').setAttribute('aria-busy', 'false');
            $('#scanGlyph').classList.remove('spin');
            $('#scanLabel').textContent = 'SCAN';
        }
    }

    renderScan(data) {
        this.stopScanBatteryPoll();
        this.scanData = data;
        this._scanSig = null;
        $('#scanGrid').innerHTML = '';   // a fresh scan starts all ticked
        this.renderScanGrid();
        this.renderScanNotes();
        const robots = data.robots || [];
        $('#scanToggleBtn').hidden = robots.length === 0;
        $('#addScannedBtn').hidden = robots.length === 0;
        $('#scanGroupNote').hidden = true;
        this.scanDone = true;
        this.updateScanCount();
        // A group clicked before any scan had run: apply it now.
        if (this.pendingGroup) {
            const g = this.pendingGroup;
            this.pendingGroup = null;
            this.applyScanGroup(g);
        }
        if (data.battery_sweep && data.battery_sweep.state === 'running') this.scheduleScanBatteryPoll();
    }

    // Scan chips grouped into battery sections. Ticks survive re-renders;
    // units new to the grid start ticked.
    renderScanGrid() {
        const grid = $('#scanGrid');
        const robots = this.scanData.robots || [];
        const sweep = this.scanData.battery_sweep;
        const running = !!sweep && sweep.state === 'running';
        const rows = robots.map((r) => {
            const group = scanBatteryGroup(r, running);
            let label;
            if (group === 'pending') label = '…';
            else if (group === 'unknown') label = '?';
            else if (r.charger_state === 'charged' && r.charging !== true) label = 'full';
            else label = `${r.battery_pct == null ? '' : `${r.battery_pct}%`}${r.charging === true ? ' chg' : ''}`.trim();
            const tip = [r.name, r.rssi == null ? 'no RSSI' : `${r.rssi} dBm`];
            if (r.best_worker) tip.push(`via ${r.best_worker}`);
            if (r.battery_pct != null) tip.push(`battery ${r.battery_pct}%`);
            if (r.battery_voltage != null) tip.push(`${r.battery_voltage} V`);
            if (r.charger_state) tip.push(r.charger_state.replace('_', ' '));
            if (r.battery_error) tip.push(`error: ${r.battery_error}`);
            else if (group === 'unknown') tip.push('battery not read');
            return { name: r.name, group, label, tip: tip.join(' · ') };
        });
        const sig = JSON.stringify(rows);
        if (sig === this._scanSig) return;
        this._scanSig = sig;
        const prev = new Map([...$$('#scanGrid input[type="checkbox"]')].map((cb) => [cb.value, cb.checked]));
        grid.innerHTML = SCAN_SECTIONS.map(([key, title]) => {
            const inSec = rows.filter((x) => x.group === key);
            if (!inSec.length) return '';
            return `<div class="scan__section">${title} (${inSec.length})</div>`
                + inSec.map((x) => {
                    const on = prev.has(x.name) ? prev.get(x.name) : true;
                    return `<label class="roster__item${on ? ' roster__item--on' : ''}" title="${safeHtml(x.tip)}">`
                        + `<input type="checkbox" value="${safeHtml(x.name)}"${on ? ' checked' : ''}>`
                        + `<span>${safeHtml(x.name)}</span>`
                        + `<span class="roster__meta roster__meta--${key}">${safeHtml(x.label)}</span></label>`;
                }).join('');
        }).join('');
        grid.querySelectorAll('input[type="checkbox"]').forEach((cb) => {
            cb.addEventListener('change', () => {
                cb.closest('.roster__item').classList.toggle('roster__item--on', cb.checked);
                this.updateScanCount();
            });
        });
        this.updateScanCount();
    }

    // One short line; the full per-worker detail lives in its tooltip.
    renderScanNotes() {
        const data = this.scanData;
        const robots = data.robots || [];
        const sweep = data.battery_sweep;
        const notes = $('#scanNotes');
        notes.innerHTML = '';
        let head = robots.length
            ? `${robots.length} found`
            : 'No advertising units found (deployed units are hidden)';
        if (robots.length && sweep && sweep.state === 'running') head += ` · battery ${sweep.done}/${sweep.total}…`;
        if (robots.length && sweep && sweep.state === 'cancelled') head += ` · battery read stopped at ${sweep.done}/${sweep.total}`;
        notes.append(head);
        const detail = [head];
        if (data.registry_loaded === false) {
            notes.append(' · no worker registry');
            detail.push('no worker registry loaded');
        }
        (data.workers || []).filter((w) => !w.ok).forEach((w) => {
            const span = document.createElement('span');
            span.className = w.busy ? 'scan__note--busy' : 'scan__note--err';
            span.textContent = w.busy ? `${w.name} busy` : `${w.name} err`;
            notes.append(' · ', span);
            detail.push(w.busy ? `${w.name} busy (${w.error})` : `${w.name}: ${w.error}`);
        });
        notes.title = detail.join('\n');
    }

    // --- Battery sweep polling (GET /api/scan/battery, every 2 s) -----------
    // Started by renderScan while the sweep runs; stops once it is done or
    // cancelled, on a new scan, or on clearScan.
    scheduleScanBatteryPoll() {
        this.scanPollTimer = setTimeout(() => this.pollScanBattery(), 2000);
    }

    stopScanBatteryPoll() {
        clearTimeout(this.scanPollTimer);
        this.scanPollTimer = null;
    }

    async pollScanBattery() {
        const data = this.scanData;
        const sweepId = data && data.battery_sweep && data.battery_sweep.id;
        let reply = null;
        try {
            const r = await fetch('/api/scan/battery');
            reply = await r.json();
        } catch (err) { /* treated as a lost sweep below */ }
        if (this.scanData !== data || !this.scanPollTimer) return;   // rescanned or cleared meanwhile
        this.scanPollTimer = null;
        const sweep = reply && reply.success ? reply.battery_sweep : null;
        if (!sweep || sweep.id !== sweepId) {
            // Our sweep is gone (server error or superseded): stop showing it as running.
            data.battery_sweep = { ...data.battery_sweep, state: 'cancelled' };
        } else {
            data.battery_sweep = sweep;
            (data.robots || []).forEach((r) => {
                if (reply.robots && reply.robots[r.name]) Object.assign(r, reply.robots[r.name]);
            });
        }
        this.renderScanGrid();
        this.renderScanNotes();
        if (data.battery_sweep.state === 'running') this.scheduleScanBatteryPoll();
    }

    clearScan() {
        this.stopScanBatteryPoll();
        this.scanData = null;
        $('#scanGrid').innerHTML = '';
        $('#scanNotes').textContent = 'Press SCAN to list advertising units.';
        $('#scanNotes').title = '';
        $('#scanToggleBtn').hidden = true;
        $('#addScannedBtn').hidden = true;
        $('#scanGroupNote').hidden = true;
        this.scanDone = false;
        this.pendingGroup = null;
        this.updateScanCount();
    }

    // --- Saved scan groups (server-side, /api/scan_groups) ------------------
    // If the routes are missing (older server) or unreachable, the group row
    // stays hidden and the rest of the NEARBY picker works as before.
    async loadScanGroups() {
        try {
            const r = await fetch('/api/scan_groups');
            if (!r.ok) throw new Error(`HTTP ${r.status}`);
            const data = await r.json();
            if (!data.success || !data.groups || typeof data.groups !== 'object') throw new Error('bad reply');
            this.scanGroups = data.groups;
        } catch (err) {
            this.scanGroups = null;
        }
        this.renderScanGroups();
    }

    renderScanGroups() {
        const row = $('#scanGroups');
        const list = $('#scanGroupList');
        list.innerHTML = '';
        if (!this.scanGroups) { row.hidden = true; return; }
        const names = Object.keys(this.scanGroups).sort((a, b) => a.localeCompare(b));
        if (!names.length) {
            const empty = document.createElement('span');
            empty.className = 'scan__group-empty';
            empty.textContent = 'No saved groups';
            list.append(empty);
        }
        names.forEach((name) => {
            const robots = this.scanGroups[name] || [];
            const chip = document.createElement('span');
            chip.className = 'scan__group';
            const apply = document.createElement('button');
            apply.type = 'button';
            apply.className = 'scan__group-apply';
            apply.textContent = name;
            apply.title = `${name} (${robots.length}): ${robots.join(', ')}`;
            apply.addEventListener('click', () => this.applyScanGroup(name));
            const del = document.createElement('button');
            del.type = 'button';
            del.className = 'scan__group-del';
            del.textContent = '×';
            del.setAttribute('aria-label', `Delete group ${name}`);
            del.addEventListener('click', () => this.deleteScanGroup(name));
            chip.append(apply, del);
            list.append(chip);
        });
        row.hidden = false;
        this.updateScanCount();
    }

    // Tick exactly the group's units present in the scan; untick the rest.
    // With no scan yet, start one and apply when results arrive.
    applyScanGroup(name) {
        const robots = (this.scanGroups || {})[name];
        if (!robots) return;
        if (!this.scanDone) {
            this.pendingGroup = name;
            this.scanNearby();
            return;
        }
        const want = new Set(robots);
        const present = new Set();
        $$('#scanGrid input[type="checkbox"]').forEach((cb) => {
            cb.checked = want.has(cb.value);
            if (cb.checked) present.add(cb.value);
            cb.closest('.roster__item').classList.toggle('roster__item--on', cb.checked);
        });
        const missing = robots.filter((n) => !present.has(n));
        const note = $('#scanGroupNote');
        note.textContent = missing.length
            ? `${name}: ${present.size}/${robots.length} · missing: ${missing.join(', ')}`
            : `${name}: all ${robots.length} found`;
        note.title = note.textContent;
        note.classList.toggle('scan__note--busy', missing.length > 0);
        note.hidden = false;
        this.updateScanCount();
    }

    async saveScanGroup() {
        const robots = this.selectedScanNames();
        if (!robots.length) { this.toast('Tick at least one unit first.', 'error', 'GROUP'); return; }
        const raw = window.prompt(`Save ${robots.length} ticked unit${robots.length === 1 ? '' : 's'} as group:`);
        if (raw == null) return;
        const name = raw.trim();
        if (!name || name.length > 40) { this.toast('Group name must be 1-40 characters.', 'error', 'GROUP'); return; }
        if (this.scanGroups && Object.prototype.hasOwnProperty.call(this.scanGroups, name)
            && !window.confirm(`Overwrite group "${name}"?`)) return;
        await this.scanGroupRequest('PUT', name, { robots }, `Group ${name} saved (${robots.length})`);
    }

    async deleteScanGroup(name) {
        if (!window.confirm(`Delete group "${name}"?`)) return;
        await this.scanGroupRequest('DELETE', name, null, `Group ${name} deleted`);
    }

    async scanGroupRequest(method, name, body, okMsg) {
        try {
            const opts = { method };
            if (body) {
                opts.headers = { 'Content-Type': 'application/json' };
                opts.body = JSON.stringify(body);
            }
            const r = await fetch(`/api/scan_groups/${encodeURIComponent(name)}`, opts);
            let data = null;
            try { data = await r.json(); } catch (e) { /* non-JSON, e.g. an HTML 404 page */ }
            if (!r.ok || !data || !data.success) {
                const verb = method === 'PUT' ? 'save' : 'delete';
                this.toast(`Group ${verb} failed: ${(data && data.message) || `HTTP ${r.status}`}`, 'error', 'GROUP');
                if (method === 'DELETE' && r.status === 404) this.loadScanGroups();
                return;
            }
            this.scanGroups = data.groups || {};
            this.renderScanGroups();
            this.toast(okMsg, 'success', 'GROUP');
        } catch (err) {
            this.toast('Group uplink lost.', 'error', 'GROUP');
        }
    }

    selectedScanNames() {
        return [...$$('#scanGrid input[type="checkbox"]:checked')].map((cb) => cb.value);
    }

    updateScanCount() {
        const n = this.selectedScanNames().length;
        const btn = $('#addScannedBtn');
        btn.textContent = `ADD SELECTED (${n})`;
        btn.disabled = n === 0;
        $('#saveGroupBtn').disabled = n === 0;
        const total = $$('#scanGrid input[type="checkbox"]').length;
        const allOn = total > 0 && n === total;
        const toggle = $('#scanToggleBtn');
        toggle.textContent = allOn ? 'NONE' : 'ALL';
        toggle.setAttribute('aria-label', allOn ? 'Select none' : 'Select all');
    }

    // Names ticked in the roster (excluding disabled/already-deployed).
    selectedRosterNames() {
        return [...$$('#rosterGrid input[type="checkbox"]:checked:not(:disabled)')]
            .map((cb) => cb.value);
    }

    // Union of roster selections and manual textarea entries, de-duped.
    collectDeployNames() {
        const seen = new Set();
        const out = [];
        [...this.selectedRosterNames(), ...this.parseCallsigns($('#spheroNamesInput').value)]
            .forEach((name) => {
                if (name && !seen.has(name)) { seen.add(name); out.push(name); }
            });
        return out;
    }

    updateBatchSummary() {
        const el = $('#batchSummary');
        if (!el) return;
        const n = this.collectDeployNames().length;
        el.textContent = `${n} callsign${n === 1 ? '' : 's'}`;
    }

    async deploySpheros(names) {
        // Friendly pre-warn for names already deployed (server stays authoritative).
        const existing = new Set(this.spheros.map((s) => s.name));
        const dupes = names.filter((n) => existing.has(n));
        if (dupes.length) {
            this.toast(`Already deployed: ${this.truncateNames(dupes)}`, 'info', 'DEPLOY');
        }
        try {
            const r = await fetch('/api/spheros/batch', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ names }),
            });
            const data = await r.json();
            if (r.status === 409) {
                // A batched deploy is already running: show it instead.
                this.toast(data.message || 'A deploy job is already running', 'error', 'DEPLOY');
                if (data.job_id) this.watchDeployJob(data.job_id);
                return;
            }
            if (!data.success) {
                this.toast(`Deploy failed: ${data.message || 'bad request'}`, 'error', 'DEPLOY');
                return;
            }
            if (data.batched) {
                // Server-side job: one robot per worker per batch. Progress
                // and the final summary come from polling the job.
                this.closeModal('addSpheroModal');
                this.toast(`Deploying ${names.length} units in ${data.job.total_batches} batches`, 'info', 'DEPLOY');
                this.renderDeployJob(data.job);
                this.watchDeployJob(data.job_id);
                return;
            }
            this.summarizeBatch(data, 'DEPLOY', 'deployed');
            this.refresh();
            // Full success → close; partial → keep open with the failed lines.
            if (data.failed === 0) {
                this.closeModal('addSpheroModal');
            } else {
                const failed = (data.results || []).filter((x) => !x.success).map((x) => x.name);
                $('#spheroNamesInput').value = failed.join('\n');
                // Re-render roster so just-deployed units disable and ticks
                // reset; failed names now live solely in the textarea.
                this.renderRoster();
                this.updateBatchSummary();
            }
        } catch (err) {
            this.toast('Deploy uplink lost.', 'error', 'DEPLOY');
        }
    }

    /* -------------------------------------------------------- batched deploy job */
    async resumeDeployJob() {
        try {
            const r = await fetch('/api/deploy_jobs/latest');
            const data = await r.json();
            if (data.job && data.job.state === 'running') {
                this.renderDeployJob(data.job);
                this.watchDeployJob(data.job.job_id);
            }
        } catch (err) {
            console.error('deploy job resume error', err);
        }
    }

    // Poll GET /api/deploy_jobs/<id> about once a second until it ends.
    watchDeployJob(jobId) {
        if (this._deployJobId === jobId) return;  // already polling it
        this._deployJobId = jobId;
        const poll = async () => {
            if (this._deployJobId !== jobId) return;
            let job = null;
            try {
                const r = await fetch(`/api/deploy_jobs/${encodeURIComponent(jobId)}`);
                job = (await r.json()).job;
            } catch (err) {
                console.error('deploy job poll error', err);
            }
            if (this._deployJobId !== jobId) return;
            if (job) {
                this.renderDeployJob(job);
                if (job.state !== 'running') {
                    this._deployJobId = null;
                    this.finishDeployJob(job);
                    return;
                }
            }
            setTimeout(poll, 1000);
        };
        setTimeout(poll, 1000);
    }

    // RELEASE HELD: fleet-level, shown when a robot holds outside a job.
    updateReleaseHeld() {
        const btn = $('#releaseHeldBtn');
        if (btn) btn.hidden = !(this.spheros.some((s) => s.holding) && !this._deployJobId);
    }

    async releaseHeld() {
        // '*' is ONE message: every held robot starts its BLE setup at once,
        // which is what dropped 9/16 robots live. Make the operator mean it.
        if (!window.confirm('RELEASE HELD releases EVERY held robot at once (not staggered). Simultaneous startups can cause BLE drops. Continue?')) return;
        try {
            const r = await fetch('/api/fleet/ble_release', { method: 'POST' });
            const data = await r.json();
            if (data.success) this.toast(`Fleet release sent (seq ${data.seq})`, 'success', 'RELEASE');
            else this.toast(`Release failed: ${data.message || r.status}`, 'error', 'RELEASE');
        } catch (err) {
            this.toast('Release uplink lost.', 'error', 'RELEASE');
        }
    }

    async releaseDeployJob() {
        const jobId = this._deployJobId;
        if (!jobId) return;
        try {
            const r = await fetch(`/api/deploy_jobs/${encodeURIComponent(jobId)}/release`, { method: 'POST' });
            const data = await r.json();
            if (data.job) this.renderDeployJob(data.job);
            const n = (data.released || []).length;
            this.toast(n ? `Releasing ${n} holding unit${n === 1 ? '' : 's'} one at a time` : 'No unit is holding', n ? 'success' : 'info', 'RELEASE');
        } catch (err) {
            this.toast('Release uplink lost.', 'error', 'RELEASE');
        }
    }

    async cancelDeployJob() {
        const jobId = this._deployJobId;
        if (!jobId) return;
        try {
            const r = await fetch(`/api/deploy_jobs/${encodeURIComponent(jobId)}/cancel`, { method: 'POST' });
            const data = await r.json();
            if (data.job) this.renderDeployJob(data.job);
            this.toast('Deploy will stop after the current batch and release its units', 'info', 'DEPLOY');
        } catch (err) {
            this.toast('Deploy uplink lost.', 'error', 'DEPLOY');
        }
    }

    finishDeployJob(job) {
        this.summarizeBatch(job, 'DEPLOY', 'deployed');
        const drops = job.batches.reduce((n, b) => n + b.drops.length, 0);
        if (drops) this.toast(`${drops} drop${drops === 1 ? '' : 's'} during deploy — see batch list`, 'error', 'DEPLOY');
        if (job.error) this.toast(`Deploy job error: ${job.error}`, 'error', 'DEPLOY');
        if (job.startup_timeouts.length) this.toast(`Startup timed out: ${this.truncateNames(job.startup_timeouts)}`, 'error', 'RELEASE');
        if (job.startup_drops.length) this.toast(`Dropped during startup: ${this.truncateNames(job.startup_drops)}`, 'error', 'RELEASE');
        const relDrops = job.releases.reduce((k, e) => k + e.drops.length, 0);
        if (relDrops) this.toast(`${relDrops} other drop${relDrops === 1 ? '' : 's'} during release waves — see list`, 'error', 'RELEASE');
        this.refresh();
    }

    // One robot inside the progress line: ✓ when connected and holding (the
    // fleet hold keeps it quiet until the single release), or released.
    deployRobotText(r) {
        const n = safeHtml(r.name);
        if (r.state === 'stable' || (r.state === 'running' && (r.holding || r.released))) return `<span class="dj-ok">${n} ✓</span>`;
        if (r.state === 'running') return `<span class="dj-wait">${n} connected, not holding</span>`;
        if (r.state === 'failed' || r.state === 'timeout') return `<span class="dj-bad">${n} ✗</span>`;
        if (r.state === 'cancelled') return `${n} –`;
        const what = r.state === 'connecting' ? (r.stage || r.status || 'connecting') : r.state;
        return `<span class="dj-wait">${n} ${safeHtml(what)}</span>`;
    }

    renderDeployJob(job) {
        const bar = $('#deployJobBar');
        if (!bar || !job) return;
        bar.hidden = false;
        const running = job.state === 'running';
        bar.classList.toggle('deploy-job--done', !running && !job.failed && !job.error);
        bar.classList.toggle('deploy-job--error', !running && (job.failed > 0 || !!job.error));
        $('#deployJobCancelBtn').hidden = !running || job.cancel_requested;
        $('#deployJobReleaseBtn').hidden = !running;
        this.updateReleaseHeld();
        $('#deployJobCloseBtn').hidden = running;

        const total = job.total_batches;
        let line;
        const rp = job.release_progress;
        if (running && rp) {
            // Staggered release: one wave at a time, waiting for startup.
            line = `Releasing ${rp.index}/${rp.total} · ${rp.robots.map(safeHtml).join(', ')} starting up…`;
        } else if (running && job.stage !== 'batches') {
            // batches -> all connected, holding -> released
            line = 'All batches done · all connected, holding · releasing';
        } else if (running) {
            const phase = { spawning: 'spawning', waiting_stable: 'waiting for stable', waiting_calm: 'waiting for fleet calm' }[job.phase] || 'starting';
            const cur = job.batches[job.current_batch - 1];
            const robots = cur ? job.robots.filter((r) => r.batch === cur.index) : [];
            line = `Deploying batch ${job.current_batch}/${total} · ${phase}`
                + (robots.length ? ` (${robots.map((r) => this.deployRobotText(r)).join(' ')})` : '')
                + (job.cancel_requested ? ' · stopping after this batch' : '');
        } else {
            const ok = job.deployed;
            const n = job.results.length;
            line = `${job.state === 'cancelled' ? 'Cancelled' : 'Done'} · ${ok}/${n} deployed in ${total} batch${total === 1 ? '' : 'es'}`;
            const relN = job.releases.reduce((k, e) => k + e.robots.length, 0);
            line += relN ? ` · released ${relN}` : ' · nothing released';
        }
        $('#deployJobLine').innerHTML = line;

        // Per-batch result list: state, duration, robots@worker, drops.
        const items = job.batches.filter((b) => b.state !== 'pending').map((b) => {
            const cls = b.state === 'stable' ? 'dj-ok' : (b.state === 'timeout' || b.state === 'failed' ? 'dj-bad' : 'dj-wait');
            const dur = b.duration_s != null ? ` ${b.duration_s}s` : '';
            const who = b.robots.map((n, i) => `${safeHtml(n)}@${safeHtml(b.workers[i])}`).join(', ');
            const drops = b.drops.length
                ? `<span class="dj-bad">drops: ${b.drops.map((d) => `${safeHtml(d.name)}(${safeHtml(d.worker || 'local')})${d.in_batch ? '*' : ''}`).join(', ')}</span>`
                : 'drops: none';
            const calm = b.calm === false ? ' · <span class="dj-bad">fleet not calm</span>' : '';
            return `<li>B${b.index} <span class="${cls}">${safeHtml(b.state)}${dur}</span> · ${who} · ${drops}${calm}</li>`;
        });
        // Release waves (final staggered release, RELEASE NOW, cancel).
        job.releases.forEach((e) => {
            const who = e.robots.map((n, i) => `${safeHtml(n)}@${safeHtml(e.workers[i] || 'local')}`).join(', ');
            const tag = e.wave ? `R${e.wave}/${e.total_waves}` : 'R*';
            let res;
            if (e.startup === null || e.startup === undefined) {
                res = e.wave ? '<span class="dj-wait">starting up…</span>' : '<span class="dj-wait">sent (not connected)</span>';
            } else {
                const cls = e.startup === 'ok' ? 'dj-ok' : 'dj-bad';
                res = `<span class="${cls}">startup ${safeHtml(e.startup)} ${e.startup_s}s</span>`;
            }
            const drops = e.drops.length
                ? `<span class="dj-bad">drops: ${e.drops.map((d) => `${safeHtml(d.name)}(${safeHtml(d.worker || 'local')})`).join(', ')}</span>`
                : 'drops: none';
            items.push(`<li>${tag} ${who} · ${res} · ${drops}${e.reason === 'manual' ? ' · manual' : ''}</li>`);
        });
        $('#deployJobBatches').innerHTML = items.join('');
    }

    // One summary toast for a batch result. `verb` is the success past-tense
    // word ('deployed'/'removed'); `data.{deployed|removed, failed, results}`.
    summarizeBatch(data, tag, verb) {
        const okCount = verb === 'deployed' ? data.deployed : data.removed;
        if (!data.failed) {
            this.toast(`${okCount} ${verb}`, 'success', tag);
            return;
        }
        const reasons = (data.results || [])
            .filter((x) => !x.success)
            .map((x) => `${x.name} (${x.reason || 'failed'})`);
        this.toast(`${okCount} ${verb}, ${data.failed} failed: ${this.truncateNames(reasons)}`, 'error', tag);
    }

    truncateNames(list, max = 3) {
        if (list.length <= max) return list.join('; ');
        return `${list.slice(0, max).join('; ')} +${list.length - max} more`;
    }

    async detachSpheros(names) {
        try {
            const r = await fetch('/api/spheros/batch_delete', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ names }),
            });
            const data = await r.json();
            if (!data.success) {
                this.toast(`Detach failed: ${data.message || 'bad request'}`, 'error', 'DETACH');
                return;
            }
            (data.results || []).forEach((x) => { if (x.success) this.selected.delete(x.name); });
            this.summarizeBatch(data, 'DETACH', 'removed');
            this.refresh();
        } catch (err) {
            this.toast('Detach uplink lost.', 'error', 'DETACH');
        }
    }

    async detachSphero(name) {
        try {
            const r = await fetch(`/api/spheros/${encodeURIComponent(name)}`, { method: 'DELETE' });
            const data = await r.json();
            if (data.success) {
                this.toast(`Unit ${name} released`, 'success', 'DETACH');
                this.refresh();
            } else {
                this.toast(`Detach failed: ${data.message}`, 'error', 'DETACH');
            }
        } catch (err) {
            this.toast('Detach uplink lost.', 'error', 'DETACH');
        }
    }

    /* -------------------------------------------------------- render: fleet */
    renderFleet() {
        const grid = $('#spheroGrid');
        const empty = $('#noSpherosMessage');

        // BROADCAST is only valid with at least one running unit.
        const broadcastBtn = $('#broadcastBtn');
        if (broadcastBtn) {
            const disabled = this.runningCount() === 0;
            broadcastBtn.disabled = disabled;
            broadcastBtn.setAttribute('aria-disabled', String(disabled));
        }

        this.updateReleaseHeld();

        // Prune selection of any units no longer present (detached out-of-band).
        const currentNames = new Set(this.spheros.map((s) => s.name));
        this.selected = new Set([...this.selected].filter((n) => currentNames.has(n)));

        if (this.spheros.length === 0) {
            grid.innerHTML = '';
            empty.classList.add('show');
            this._lastFleetSig = '';
            this.updateSelectionBar();
            this.renderIrFormation();
            return;
        }
        empty.classList.remove('show');

        // Signature of everything that affects tile structure / static data.
        // [UPT] is computed client-side from added_at and is updated in place
        // below, so it must not be part of this signature.
        const sig = this.spheros
            .map((s) => `${s.name}|${s.port}|${s.status}|${s.added_at}|${s.url}|${s.stage || ''}|${s.holding ? 1 : 0}|${s.battery}`)
            .join('::');

        if (sig === this._lastFleetSig) {
            // Fleet shape unchanged — checkboxes still exist; only refresh
            // dynamic [UPT] cells. (Selection already pruned above.)
            this.spheros.forEach((s) => {
                const tile = document.getElementById(`unit-${s.name}`);
                if (!tile) return;
                const uptCell = tile.querySelector('.unit__upt');
                if (uptCell) uptCell.textContent = this.formatAge(s.added_at);
            });
            this.updateSelectionBar();
            return;
        }
        this._lastFleetSig = sig;

        grid.innerHTML = this.spheros.map((s, i) => this.unitTile(s, i)).join('');

        this.spheros.forEach((s) => {
            const open = document.getElementById(`open-${s.name}`);
            const detach = document.getElementById(`detach-${s.name}`);
            const sel = document.getElementById(`sel-${s.name}`);
            if (open) open.addEventListener('click', () => window.open(this.consoleUrl(s.url), '_blank'));
            if (detach) detach.addEventListener('click', () => this.requestDetach(s.name));
            if (sel) {
                sel.checked = this.selected.has(s.name);
                sel.addEventListener('change', () => {
                    if (sel.checked) this.selected.add(s.name);
                    else this.selected.delete(s.name);
                    this.updateSelectionBar();
                });
            }
        });
        this.updateSelectionBar();
        this.renderIrFormation();
    }

    updateSelectionBar() {
        const bar = $('#fleetSelectBar');
        const count = $('#selectedCount');
        const selBtn = $('#detachSelectedBtn');
        if (!bar) return;
        bar.hidden = this.spheros.length === 0;
        if (count) count.textContent = `[ ${this.selected.size} SELECTED ]`;
        if (selBtn) selBtn.disabled = this.selected.size === 0;
    }

    // The instance url points at the host the WebSocket server runs on (the
    // worker, for remote instances). Browsers only reach the coordinator, which
    // relays remote instances on the same port, so rewrite the host to this
    // page's host while keeping port/path. Harmless for local instances.
    consoleUrl(url) {
        try {
            const u = new URL(url, window.location.href);
            u.protocol = window.location.protocol;
            u.hostname = window.location.hostname;
            return u.toString();
        } catch (err) {
            return url;
        }
    }

    unitTile(s, i) {
        const state = (s.status || 'stopped').toLowerCase();
        const stateLabel = state.toUpperCase();
        const dotState = state === 'running' ? 'online' : ((state === 'starting' || state === 'connecting' || state === 'reconnecting') ? 'starting' : 'error');
        const uptime = this.formatAge(s.added_at);
        const safe = (str) => String(str).replace(/[<>&"]/g, (c) => ({'<':'&lt;','>':'&gt;','&':'&amp;','"':'&quot;'}[c]));
        const delay = (i * 60).toString();
        // Sub-label: pre-connect stage (initializing / connecting, from the
        // controller's ~1 Hz beacon) and the BLE quiet-gate hold.
        const subs = [];
        if (s.stage) subs.push(`<span class="unit__badge">${safe(s.stage)}</span>`);
        if (s.holding && ['running', 'connecting', 'reconnecting'].includes(state)) {
            subs.push('<span class="unit__badge unit__badge--hold" title="BLE quiet gate: holding traffic while a neighbour connects">BLE quiet</span>');
        }
        // battery is null until a connected heartbeat reports it (not LOW).
        const lowBat = s.battery != null && s.battery < BATTERY_AVAILABLE_PCT;

        return `
        <article id="unit-${safe(s.name)}" class="unit${lowBat ? ' unit--lowbat' : ''}" style="animation-delay:${delay}ms">
            <div class="unit__head">
                <input type="checkbox" id="sel-${safe(s.name)}" class="unit__select" aria-label="Select ${safe(s.name)}">
                <span class="unit__name">${safe(s.name)}</span>
                <span class="unit__state" data-state="${state === 'running' ? 'online' : state}">
                    <span class="dot" data-state="${dotState}"></span>
                    ${stateLabel}
                </span>
            </div>
            <div class="unit__sub"${subs.length ? '' : ' hidden'}>${subs.join('')}</div>
            <div class="unit__rows">
                <span class="unit__k">[CH]</span>      <span class="unit__v">${s.port}</span>
                <span class="unit__k">[UPT]</span>     <span class="unit__v unit__upt">${uptime}</span>
                <span class="unit__k">[URL]</span>     <span class="unit__v">${safe(s.url)}</span>
                <span class="unit__k">[STATE]</span>   <span class="unit__v">${stateLabel}</span>
                <span class="unit__k">[BAT]</span>     <span class="unit__v">${s.battery != null ? `${s.battery}%` : '--'}</span>
            </div>
            <div class="unit__actions">
                <button id="open-${safe(s.name)}" class="action action--accent">
                    <span class="action__glyph">▸</span>
                    <span class="action__label">CONSOLE</span>
                </button>
                <button id="detach-${safe(s.name)}" class="action action--danger">
                    <span class="action__glyph">×</span>
                    <span class="action__label">DETACH</span>
                </button>
            </div>
        </article>`;
    }

    /* -------------------------------------------------------- render: follow/evade (IR) */
    // Running units only — IR tasks dispatch to running instances.
    irUnits() {
        return this.spheros.filter((s) => s.status === 'running');
    }

    // Broadcasters in stable fleet order, capped at the channel-pair count (4).
    irBroadcasterList() {
        return this.irUnits()
            .map((s) => s.name)
            .filter((n) => this.irBroadcasters.has(n))
            .slice(0, 4);
    }

    renderIrFormation() {
        const grid = $('#irFormationGrid');
        const empty = $('#irFormationEmpty');
        if (!grid) return;

        const units = this.irUnits();
        const names = units.map((s) => s.name);
        const present = new Set(names);

        // Prune stale state for units no longer running (detached / down).
        this.irBroadcasters = new Set([...this.irBroadcasters].filter((n) => present.has(n)));
        Object.keys(this.irRoles).forEach((n) => { if (!present.has(n)) delete this.irRoles[n]; });

        if (units.length === 0) {
            grid.innerHTML = '';
            if (empty) empty.classList.add('show');
            this._lastIrSig = '';
            this.updateIrReadouts();
            return;
        }
        if (empty) empty.classList.remove('show');

        // Re-render only on fleet-shape change OR after a local interaction
        // (which clears _lastIrSig) so the 5s poll can't wipe selections.
        const sig = names.join('::');
        if (sig === this._lastIrSig) {
            this.updateIrReadouts();
            return;
        }
        this._lastIrSig = sig;

        const broadcasters = this.irBroadcasterList();
        const bcastSet = new Set(broadcasters);
        const pairs = ['CH 0/1', 'CH 2/3', 'CH 4/5', 'CH 6/7'];
        const full = broadcasters.length >= 4;

        grid.innerHTML = units.map((s) => {
            const name = s.name;
            const sn = safeHtml(name);
            const isBcast = bcastSet.has(name);
            const role = (this.irRoles[name] && this.irRoles[name].role) || 'none';
            const under = (this.irRoles[name] && this.irRoles[name].under) || '';
            // Disable broadcaster checkbox if 4 chosen (and not this unit), or
            // if this unit already has a follow/evade role.
            const cbDisabled = (!isBcast && full) || (!isBcast && role !== 'none');
            const chip = isBcast
                ? `<span class="ir-chip">${pairs[broadcasters.indexOf(name)] || 'CH —'}</span>`
                : '';

            // "under" options: current broadcasters (excluding self).
            const underOpts = broadcasters
                .filter((b) => b !== name)
                .map((b) => `<option value="${safeHtml(b)}"${b === under ? ' selected' : ''}>${safeHtml(b)}</option>`)
                .join('');

            const roleControls = isBcast ? `<span class="ir-row__bcast">IS A BROADCASTER</span>` : `
                <select class="field ir-row__role" data-ir-role="${sn}" aria-label="Role for ${sn}">
                    <option value="none"${role === 'none' ? ' selected' : ''}>none</option>
                    <option value="follow"${role === 'follow' ? ' selected' : ''}>follow</option>
                    <option value="evade"${role === 'evade' ? ' selected' : ''}>evade</option>
                </select>
                <select class="field ir-row__under" data-ir-under="${sn}" aria-label="Broadcaster for ${sn}"${role === 'none' ? ' disabled' : ''}>
                    <option value="">— under —</option>
                    ${underOpts}
                </select>`;

            return `
            <div class="ir-row">
                <label class="ir-row__bcastcell">
                    <input type="checkbox" data-ir-bcast="${sn}"${isBcast ? ' checked' : ''}${cbDisabled ? ' disabled' : ''} aria-label="Broadcaster ${sn}">
                    <span class="ir-row__name">${sn}</span>
                </label>
                ${chip}
                <div class="ir-row__roles">${roleControls}</div>
            </div>`;
        }).join('');

        // Wire interaction handlers. Any change updates state, clears the sig so
        // the next render rebuilds, then re-renders immediately.
        grid.querySelectorAll('[data-ir-bcast]').forEach((cb) => {
            cb.addEventListener('change', () => {
                const n = cb.getAttribute('data-ir-bcast');
                if (cb.checked) {
                    if (this.irBroadcasterList().length >= 4) { cb.checked = false; return; }
                    this.irBroadcasters.add(n);
                    delete this.irRoles[n];               // can't be both
                } else {
                    this.irBroadcasters.delete(n);
                }
                this._lastIrSig = '';
                this.renderIrFormation();
            });
        });
        grid.querySelectorAll('[data-ir-role]').forEach((sel) => {
            sel.addEventListener('change', () => {
                const n = sel.getAttribute('data-ir-role');
                const role = sel.value;
                const prev = this.irRoles[n] || {};
                this.irRoles[n] = { role, under: role === 'none' ? null : (prev.under || null) };
                this._lastIrSig = '';
                this.renderIrFormation();
            });
        });
        grid.querySelectorAll('[data-ir-under]').forEach((sel) => {
            sel.addEventListener('change', () => {
                const n = sel.getAttribute('data-ir-under');
                const prev = this.irRoles[n] || { role: 'none' };
                this.irRoles[n] = { role: prev.role, under: sel.value || null };
                this._lastIrSig = '';
                this.renderIrFormation();
            });
        });

        this.updateIrReadouts();
    }

    updateIrReadouts() {
        const bcount = $('#irBroadcasterCount');
        const acount = $('#irAssignableCount');
        if (bcount) bcount.textContent = this.irBroadcasterList().length;
        if (acount) {
            const broadcasters = new Set(this.irBroadcasterList());
            acount.textContent = this.irUnits().filter((s) => !broadcasters.has(s.name)).length;
        }
    }

    // Assemble {broadcasters:[{name, followers, evaders}]} from current state.
    // Roles whose `under` isn't a current broadcaster are skipped.
    buildIrPayload() {
        const broadcasters = this.irBroadcasterList();
        const bset = new Set(broadcasters);
        const out = broadcasters.map((name) => ({ name, followers: [], evaders: [] }));
        const byName = Object.fromEntries(out.map((b) => [b.name, b]));
        Object.entries(this.irRoles).forEach(([name, info]) => {
            if (!info || info.role === 'none') return;
            if (!info.under || !bset.has(info.under)) return;
            const target = byName[info.under];
            if (info.role === 'follow') target.followers.push(name);
            else if (info.role === 'evade') target.evaders.push(name);
        });
        return { broadcasters: out };
    }

    async applyIrFormation() {
        const payload = this.buildIrPayload();
        if (payload.broadcasters.length === 0) {
            this.toast('Pick at least one broadcaster.', 'error', 'IR');
            return;
        }
        try {
            const r = await fetch('/api/ir_formation', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify(payload),
            });
            const data = await r.json();
            if (!data.success) {
                this.toast(`IR formation failed: ${data.message || 'bad request'}`, 'error', 'IR');
                return;
            }
            const dispatched = data.dispatched;
            const failed = data.failed;
            if (failed === 0) {
                this.toast(`IR formation set on ${dispatched} unit${dispatched === 1 ? '' : 's'}`, 'success', 'IR');
            } else {
                const failedNames = (data.results || []).filter((x) => !x.success).map((x) => x.name);
                this.toast(`${dispatched} set, ${failed} failed: ${this.truncateNames(failedNames)}`, 'error', 'IR');
            }
        } catch (e) {
            this.toast('IR uplink lost.', 'error', 'IR');
        }
    }

    async stopAllIr() {
        try {
            const r = await fetch('/api/ir_stop', { method: 'POST' });
            const data = await r.json();
            const results = data.results || [];
            const failed = results.filter((x) => !x.success);
            if (failed.length === 0) {
                this.toast(`IR cleared on ${results.length} unit${results.length === 1 ? '' : 's'}`, 'success', 'IR');
            } else {
                this.toast(`IR stop: ${failed.length} failed: ${this.truncateNames(failed.map((x) => x.name))}`, 'error', 'IR');
            }
        } catch (e) {
            this.toast('IR uplink lost.', 'error', 'IR');
        }
    }

    /* -------------------------------------------------------- render: header */
    updateTelemetry() {
        $('#spheroCount').textContent = this.spheros.length;
        $('#capacityFill').textContent = this.spheros.length;
        $('#lastSync').textContent = this.lastSyncAt ? this.formatClock(this.lastSyncAt) : '—';
    }

    /* -------------------------------------------------------- link health */
    linkUp() {
        if (!this.linkOk) {
            this.toast('Backend reconnected', 'success', 'LINK');
        }
        this.linkOk = true;
        $('#linkDot').dataset.state = 'online';
        $('#linkLabel').textContent = 'NOMINAL';
    }
    linkDown() {
        if (this.linkOk) {
            this.toast('Backend uplink lost', 'error', 'LINK');
        }
        this.linkOk = false;
        $('#linkDot').dataset.state = 'error';
        $('#linkLabel').textContent = 'NO LINK';
    }

    /* -------------------------------------------------------- modal helpers */
    /* -------------------------------------------------------- broadcast */
    runningCount() {
        return this.spheros.filter((s) => s.status === 'running').length;
    }

    openBroadcast() {
        const count = this.runningCount();
        if (count === 0) {
            this.toast('No units deployed.', 'info', 'BROADCAST');
            return;
        }
        // Seed the bundle from whatever JSON is currently in the textarea
        // (`[]` on first open), then render the full builder.
        this.syncBundleFromJson();
        this.renderBuilder();
        $('#broadcastSummary').textContent =
            `${count} unit${count === 1 ? '' : 's'} · fires at now + lead`;
        const cd = $('#broadcastCountdown');
        cd.hidden = true;
        cd.textContent = '';
        this.openModal('broadcastModal');
    }

    /* ---- builder render ---- */

    renderBuilder() {
        this.renderPalette();
        this.renderBundle();
        this.syncJsonFromBundle();
        this.updateConflicts();
    }

    // Palette of draggable task cards, built once from TASK_CLASS.
    renderPalette() {
        if (this._paletteBuilt) return;
        const pal = $('#broadcastPalette');
        if (!pal) return;
        pal.textContent = '';
        Object.keys(TASK_CLASS).forEach((type) => {
            const cls = classOf(type);
            const chip = document.createElement('button');
            chip.type = 'button';
            chip.className = 'palette__card';
            chip.draggable = true;
            chip.dataset.type = type;
            chip.dataset.role = cls.role;
            chip.setAttribute('role', 'listitem');
            chip.title = `${type} (${cls.role}) — drag to a lane or click to add`;
            const glyph = cls.role === 'owner' ? '◆' : '○';
            chip.textContent = `${type} ${glyph}`;   // textContent: no innerHTML
            pal.appendChild(chip);
        });
        this._paletteBuilt = true;
    }

    // Build the lane columns (once) then (re)distribute cards into them.
    renderBundle() {
        const board = $('#broadcastBoard');
        if (!board) return;
        if (!board.children.length) {
            LANES.forEach((lane) => {
                const col = document.createElement('div');
                col.className = 'lane';
                col.dataset.lane = lane.id;
                col.setAttribute('role', 'list');
                col.setAttribute('aria-label', `${lane.label} lane`);
                const head = document.createElement('div');
                head.className = 'lane__head';
                const name = document.createElement('span');
                name.className = 'lane__name';
                name.textContent = lane.label;
                const flag = document.createElement('span');
                flag.className = 'lane__flag';
                flag.hidden = true;
                head.append(name, flag);
                const items = document.createElement('div');
                items.className = 'lane__items';
                const drop = document.createElement('div');
                drop.className = 'lane__drop';
                drop.textContent = 'drop task';
                col.append(head, items, drop);
                board.appendChild(col);
            });
        }
        // Clear all lane item containers.
        $$('#broadcastBoard .lane__items').forEach((c) => { c.textContent = ''; });
        // Place each task. '*' (exclusive owners) render into every lane's items
        // so the operator sees the lane is taken; conflict counting handles them.
        for (const task of this.bundle) {
            const lane = laneFor(task);
            const targets = lane === '*'
                ? LANES.map((l) => l.id)
                : [LANES.some((l) => l.id === lane) ? lane : 'CONFIG'];
            targets.forEach((laneId, idx) => {
                const items = $(`#broadcastBoard .lane[data-lane="${laneId}"] .lane__items`);
                if (items) items.appendChild(this.buildCard(task, idx > 0));
            });
        }
    }

    // Build one placed card. `ghost` = a duplicate rendering of an exclusive
    // owner in a secondary lane (read-only, no editors).
    buildCard(task, ghost = false) {
        const cls = classOf(task.task_type);
        const card = document.createElement('div');
        card.className = `card card--${cls.role}`;
        card.dataset.uid = task._uid;
        card.draggable = !ghost;
        card.setAttribute('role', 'listitem');
        if (ghost) card.classList.add('card--ghost');

        const head = document.createElement('div');
        head.className = 'card__head';
        const typeEl = document.createElement('span');
        typeEl.className = 'card__type';
        typeEl.textContent = `${cls.role === 'owner' ? '◆' : '○'} ${task.task_type}`;
        head.appendChild(typeEl);
        if (!ghost) {
            const right = document.createElement('span');
            const jbtn = document.createElement('button');
            jbtn.type = 'button';
            jbtn.className = 'card__json';
            jbtn.textContent = '{…}';
            jbtn.title = 'Edit full parameters as JSON';
            jbtn.dataset.uid = task._uid;
            jbtn.dataset.act = 'json';
            const rm = document.createElement('button');
            rm.type = 'button';
            rm.className = 'card__rm';
            rm.textContent = '✕';
            rm.title = 'Remove task';
            rm.setAttribute('aria-label', `Remove ${task.task_type}`);
            rm.dataset.uid = task._uid;
            rm.dataset.act = 'rm';
            right.append(jbtn, rm);
            head.appendChild(right);
        }
        card.appendChild(head);

        if (ghost) {
            const note = document.createElement('div');
            note.className = 'card__ghostnote';
            note.textContent = '(occupies lane)';
            card.appendChild(note);
            return card;
        }

        // Inline param editors.
        const fields = CARD_FIELDS[task.task_type] || [];
        const params = task.parameters || (task.parameters = {});
        fields.forEach(([key, kind]) => {
            card.appendChild(this.buildField(task._uid, 'param', key, kind, params[key]));
        });
        // Per-card start_offset (always present).
        card.appendChild(this.buildField(task._uid, 'offset', 'start_offset', '#', task.start_offset));
        return card;
    }

    buildField(uid, scope, key, kind, value) {
        const row = document.createElement('label');
        row.className = 'card__field';
        const lbl = document.createElement('span');
        lbl.textContent = key === 'start_offset' ? '@s' : key;
        let input;
        if (kind.startsWith('sel:')) {
            input = document.createElement('select');
            kind.slice(4).split(',').forEach((opt) => {
                const o = document.createElement('option');
                o.value = opt;
                o.textContent = opt;
                if (String(value) === opt) o.selected = true;
                input.appendChild(o);
            });
        } else {
            input = document.createElement('input');
            input.type = kind === '#' ? 'number' : 'text';
            input.value = value == null ? '' : value;
            if (kind === '#') input.step = 'any';
        }
        input.dataset.uid = uid;
        input.dataset.scope = scope;
        input.dataset.key = key;
        input.dataset.kind = kind;
        row.append(lbl, input);
        return row;
    }

    /* ---- mutations ---- */

    addTaskToLane(type, laneId) {
        const cls = classOf(type);
        const task = {
            _uid: nextUid(),
            task_type: type,
            parameters: cloneParams(BROADCAST_DEFAULTS[type] ?? {}),
            start_offset: 0,
        };
        // Modifier with a per-lane variant (set_led): seed the lane-deciding
        // param from the drop target so it lands where it was dropped.
        if (cls.role === 'modifier' && cls.laneFor && type === 'set_led' && laneId) {
            const led = Object.keys(LED_LANE_BY_TYPE).find((k) => LED_LANE_BY_TYPE[k] === laneId);
            if (led) task.parameters.led_type = led;
        }
        this.bundle.push(task);
        this.afterMutate();
    }

    addTaskToHomeLane(type) {
        const cls = classOf(type);
        const home = cls.laneFor ? null : (cls.lane === '*' ? null : cls.lane);
        this.addTaskToLane(type, home);
    }

    moveTask(uid, laneId) {
        const task = this.bundle.find((t) => t._uid === uid);
        if (!task) return;
        const cls = classOf(task.task_type);
        if (cls.role === 'owner') {
            // Owners have a fixed home lane; can't be relocated.
            this.toast(`${task.task_type} is an owner — fixed to its lane.`, 'info', 'BROADCAST');
            return;
        }
        // Modifier with a lane-deciding param (set_led): update that param.
        if (cls.laneFor && task.task_type === 'set_led') {
            const led = Object.keys(LED_LANE_BY_TYPE).find((k) => LED_LANE_BY_TYPE[k] === laneId);
            if (led) { task.parameters.led_type = led; this.afterMutate(); }
            return;
        }
        // Pure modifiers have a fixed lane by type — moving is a no-op.
    }

    removeTask(uid) {
        this.bundle = this.bundle.filter((t) => t._uid !== uid);
        this.afterMutate();
    }

    editCardField(uid, scope, key, kind, raw) {
        const task = this.bundle.find((t) => t._uid === uid);
        if (!task) return;
        let value = raw;
        if (kind === '#') {
            value = raw === '' ? 0 : Number(raw);
            if (!Number.isFinite(value)) value = 0;
        }
        if (scope === 'offset') {
            task.start_offset = value;
        } else {
            task.parameters = task.parameters || {};
            task.parameters[key] = value;
        }
        // set_led.led_type changes the card's lane → full re-render needed.
        if (scope === 'param' && key === 'led_type') {
            this.afterMutate();
        } else {
            this.syncJsonFromBundle();
            this.updateConflicts();
        }
    }

    clearBroadcastBundle() {
        this.bundle = [];
        this.afterMutate();
    }

    afterMutate() {
        this.renderBundle();
        this.syncJsonFromBundle();
        this.updateConflicts();
    }

    /* ---- JSON <-> bundle sync ---- */

    syncJsonFromBundle() {
        if (this._syncing) return;
        this._syncing = true;
        $('#broadcastParams').value = JSON.stringify(this.bundle.map(stripUid), null, 2);
        this._syncing = false;
    }

    // Parse the advanced JSON view; on success replace the bundle (fresh _uids)
    // and re-render. On bad/non-array JSON, leave the bundle untouched + warn.
    syncBundleFromJson() {
        if (this._syncing) return;
        const hint = $('#broadcastLanes');
        const raw = ($('#broadcastParams').value || '').trim();
        let arr;
        if (!raw) {
            arr = [];
        } else {
            try {
                arr = JSON.parse(raw);
            } catch (e) {
                if (hint) { hint.hidden = false; hint.textContent = '⚠ bundle is not valid JSON — board unchanged'; }
                return;
            }
        }
        if (!Array.isArray(arr)) {
            if (hint) { hint.hidden = false; hint.textContent = '⚠ bundle must be a JSON array — board unchanged'; }
            return;
        }
        this.bundle = arr.map((item) => ({
            _uid: nextUid(),
            task_type: (item && item.task_type) || '',
            parameters: (item && item.parameters) || {},
            start_offset: item && Number.isFinite(item.start_offset) ? item.start_offset : 0,
        }));
        this.renderBundle();
        this.updateConflicts();
    }

    /* ---- conflict detection + policy ---- */

    // Set of lane ids holding >=2 OWNERS. Modifiers are excluded entirely.
    // Exclusive owners ('*') count toward every lane.
    laneConflicts() {
        const counts = {};
        for (const task of this.bundle) {
            if (classOf(task.task_type).role !== 'owner') continue;
            const lane = laneFor(task);
            const lanes = lane === '*' ? LANES.map((l) => l.id) : [lane];
            for (const id of lanes) counts[id] = (counts[id] || 0) + 1;
        }
        const out = new Set();
        Object.keys(counts).forEach((id) => { if (counts[id] >= 2) out.add(id); });
        return out;
    }

    updateConflicts() {
        const conflicts = this.laneConflicts();
        const ownerCount = {};
        for (const task of this.bundle) {
            if (classOf(task.task_type).role !== 'owner') continue;
            const lane = laneFor(task);
            const lanes = lane === '*' ? LANES.map((l) => l.id) : [lane];
            for (const id of lanes) ownerCount[id] = (ownerCount[id] || 0) + 1;
        }
        $$('#broadcastBoard .lane').forEach((col) => {
            const id = col.dataset.lane;
            const bad = conflicts.has(id);
            col.dataset.conflict = bad ? 'true' : 'false';
            col.setAttribute('aria-invalid', bad ? 'true' : 'false');
            const flag = col.querySelector('.lane__flag');
            if (flag) {
                flag.hidden = !bad;
                if (bad) flag.textContent = `⚠ ${ownerCount[id]} owners — keep one`;
            }
        });
        // BROADCAST disabled while any conflict exists.
        const confirm = $('#confirmBroadcastBtn');
        if (confirm) confirm.disabled = conflicts.size > 0;
        // Summary line in the advanced JSON details.
        const hint = $('#broadcastLanes');
        if (hint) {
            if (this.bundle.length === 0) {
                hint.hidden = true;
                hint.textContent = '';
            } else if (conflicts.size > 0) {
                hint.hidden = false;
                hint.textContent = `⚠ lane conflict: ${[...conflicts].join(', ')} · controller will reject`;
            } else {
                const stagger = this.bundle.map((t) => {
                    const lane = laneFor(t);
                    const off = Number.isFinite(t.start_offset) ? t.start_offset : 0;
                    return `${lane === '*' ? 'ALL' : lane} @${off}s`;
                });
                hint.hidden = false;
                hint.textContent = `lanes: ${stagger.join(', ')}`;
            }
        }
    }

    /* ---- drag-and-drop (delegated, attached once) ---- */

    bindBuilderDnd() {
        const palette = $('#broadcastPalette');
        const board = $('#broadcastBoard');
        if (!palette || !board) return;

        // Palette: click-to-add (a11y/touch) + dragstart.
        palette.addEventListener('click', (e) => {
            const chip = e.target.closest('.palette__card');
            if (chip) this.addTaskToHomeLane(chip.dataset.type);
        });
        palette.addEventListener('dragstart', (e) => {
            const chip = e.target.closest('.palette__card');
            if (!chip) return;
            e.dataTransfer.setData('text/x-task-type', chip.dataset.type);
            e.dataTransfer.effectAllowed = 'copy';
        });

        // Board: card actions (remove / JSON popover) + inline field edits.
        board.addEventListener('click', (e) => {
            const btn = e.target.closest('[data-act]');
            if (!btn) return;
            if (btn.dataset.act === 'rm') this.removeTask(btn.dataset.uid);
            else if (btn.dataset.act === 'json') this.openCardJson(btn.dataset.uid);
        });
        board.addEventListener('input', (e) => {
            const input = e.target.closest('[data-key]');
            if (!input) return;
            this.editCardField(input.dataset.uid, input.dataset.scope,
                input.dataset.key, input.dataset.kind, input.value);
        });
        board.addEventListener('dragstart', (e) => {
            const card = e.target.closest('.card');
            if (!card || !card.draggable) return;
            e.dataTransfer.setData('text/x-task-uid', card.dataset.uid);
            e.dataTransfer.effectAllowed = 'move';
            card.classList.add('dragging');
        });
        board.addEventListener('dragend', (e) => {
            const card = e.target.closest('.card');
            if (card) card.classList.remove('dragging');
            $$('#broadcastBoard .lane').forEach((l) => l.classList.remove('lane--drop-ok', 'lane--drop-block'));
        });
        board.addEventListener('dragover', (e) => {
            const lane = e.target.closest('.lane');
            if (!lane) return;
            e.preventDefault();
            const type = e.dataTransfer.getData('text/x-task-type');
            // Owner into an occupied owner-lane → block styling (drop still
            // accepted per policy, but flagged).
            const occupied = lane.dataset.conflict === 'true'
                || this.bundle.some((t) => classOf(t.task_type).role === 'owner' && laneFor(t) === lane.dataset.lane);
            const wouldBeOwner = type && classOf(type).role === 'owner';
            lane.classList.toggle('lane--drop-block', !!(wouldBeOwner && occupied));
            lane.classList.toggle('lane--drop-ok', !(wouldBeOwner && occupied));
        });
        board.addEventListener('dragleave', (e) => {
            const lane = e.target.closest('.lane');
            if (lane) lane.classList.remove('lane--drop-ok', 'lane--drop-block');
        });
        board.addEventListener('drop', (e) => {
            const lane = e.target.closest('.lane');
            if (!lane) return;
            e.preventDefault();
            lane.classList.remove('lane--drop-ok', 'lane--drop-block');
            const laneId = lane.dataset.lane;
            const uid = e.dataTransfer.getData('text/x-task-uid');
            if (uid) { this.moveTask(uid, laneId); return; }
            const type = e.dataTransfer.getData('text/x-task-type');
            if (type) this.addTaskToLane(type, laneId);
        });
    }

    // Minimal JSON popover for a card's full parameters (edit-on-confirm).
    openCardJson(uid) {
        const task = this.bundle.find((t) => t._uid === uid);
        if (!task) return;
        const current = JSON.stringify(task.parameters || {}, null, 2);
        const edited = window.prompt(`Parameters for ${task.task_type} (JSON):`, current);
        if (edited == null) return;
        let parsed;
        try {
            parsed = JSON.parse(edited);
        } catch (e) {
            this.toast('Invalid JSON — parameters unchanged.', 'error', 'BROADCAST');
            return;
        }
        if (typeof parsed !== 'object' || parsed === null || Array.isArray(parsed)) {
            this.toast('Parameters must be a JSON object.', 'error', 'BROADCAST');
            return;
        }
        task.parameters = parsed;
        this.afterMutate();
    }

    async sendBroadcast() {
        // Guard: never send while any owner-lane conflict exists.
        if (this.laneConflicts().size > 0) {
            this.toast('Resolve lane conflicts before broadcasting.', 'error', 'BROADCAST');
            return;
        }
        const tasks = this.bundle.map(stripUid);
        if (tasks.length === 0) {
            this.toast('Bundle is empty — add at least one task.', 'info', 'BROADCAST');
            return;
        }
        for (const item of tasks) {
            if (typeof item.task_type !== 'string' || !item.task_type.trim()) {
                this.toast('Each bundle entry needs a task_type.', 'error', 'BROADCAST');
                return;
            }
        }

        let startOffset = parseFloat($('#broadcastLead').value);
        if (!Number.isFinite(startOffset) || startOffset < 0.5) startOffset = 0.5;

        try {
            const r = await fetch('/api/broadcast_task', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ tasks, start_offset: startOffset }),
            });
            const data = await r.json();
            if (!data.success) {
                this.toast(`Broadcast failed: ${data.message || 'bad request'}`, 'error', 'BROADCAST');
                return;
            }
            const sent = data.sent;
            const failed = data.failed;
            if (failed === 0) {
                this.toast(`Broadcast to ${sent} unit${sent === 1 ? '' : 's'}, start in ${data.start_offset}s`, 'success', 'BROADCAST');
            } else {
                const failedNames = (data.results || []).filter((x) => !x.success).map((x) => x.name);
                this.toast(`${sent} sent, ${failed} failed: ${this.truncateNames(failedNames)}`, 'error', 'BROADCAST');
            }
            this.startCountdown(data.start_offset);
        } catch (e) {
            this.toast('Broadcast uplink lost.', 'error', 'BROADCAST');
        }
    }

    startCountdown(offset) {
        const cd = $('#broadcastCountdown');
        if (this._countdownTimer) clearInterval(this._countdownTimer);
        let remaining = Math.max(1, Math.ceil(offset));
        cd.hidden = false;
        cd.textContent = `START IN ${remaining}…`;
        this._countdownTimer = setInterval(() => {
            remaining -= 1;
            if (remaining > 0) {
                cd.textContent = `START IN ${remaining}…`;
            } else {
                cd.textContent = 'GO';
                clearInterval(this._countdownTimer);
                this._countdownTimer = null;
                setTimeout(() => this.closeModal('broadcastModal'), 600);
            }
        }, 1000);
    }

    openModal(id, focusId) {
        const m = document.getElementById(id);
        m.classList.add('show');
        if (focusId) {
            const f = document.getElementById(focusId);
            if (f) { f.value = ''; setTimeout(() => f.focus(), 30); }
        }
    }
    closeModal(id) { document.getElementById(id).classList.remove('show'); }
    requestDetach(name) {
        this.pendingBatchDetach = null;
        this.pendingDetach = name;
        $('#removeConfirmText').textContent =
            `Release unit "${name}"? This terminates the WebSocket server on its channel and stops every attached controller.`;
        this.openModal('confirmRemoveModal');
    }
    requestBatchDetach(names) {
        if (!names.length) { this.toast('No units selected.', 'error', 'DETACH'); return; }
        this.pendingDetach = null;
        this.pendingBatchDetach = names;
        const n = names.length;
        $('#removeConfirmText').textContent =
            `Release ${n} unit${n === 1 ? '' : 's'}? This terminates each unit's WebSocket server and stops every attached controller.`;
        this.openModal('confirmRemoveModal');
    }

    /* -------------------------------------------------------- toast */
    toast(message, kind = 'info', tag = 'INFO') {
        const t = document.createElement('div');
        t.className = `toast toast--${kind}`;
        t.innerHTML = `<span class="toast__tag">[${tag}]</span>${message.replace(/[<>&]/g, (c) => ({'<':'&lt;','>':'&gt;','&':'&amp;'}[c]))}`;
        document.body.appendChild(t);
        setTimeout(() => {
            t.classList.add('toast--out');
            setTimeout(() => t.remove(), 220);
        }, 3200);
    }

    /* -------------------------------------------------------- format helpers */
    formatAge(unixSec) {
        if (!unixSec) return '—';
        const sec = Math.max(0, Math.floor(Date.now() / 1000 - unixSec));
        if (sec < 60)      return `${sec}S`;
        if (sec < 3600)    return `${Math.floor(sec / 60)}M ${sec % 60}S`;
        if (sec < 86400)   return `${Math.floor(sec / 3600)}H ${Math.floor((sec % 3600) / 60)}M`;
        return `${Math.floor(sec / 86400)}D ${Math.floor((sec % 86400) / 3600)}H`;
    }
    formatClock(ms) {
        const d = new Date(ms);
        const hh = String(d.getHours()).padStart(2, '0');
        const mm = String(d.getMinutes()).padStart(2, '0');
        const ss = String(d.getSeconds()).padStart(2, '0');
        return `${hh}:${mm}:${ss}`;
    }
}

document.addEventListener('DOMContentLoaded', () => {
    window.scs = new ControlStation();
});
