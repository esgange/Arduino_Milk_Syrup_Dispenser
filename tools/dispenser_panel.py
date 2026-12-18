#!/usr/bin/env python3
"""Barns dispenser and steam wand panel. Connects through the Raspberry Pi over SSH."""

import time
import tkinter as tk
from datetime import datetime
from tkinter import messagebox, simpledialog, ttk

try:
    from .panel_link import HOST, Connection, command, line_label, wand_command
except ImportError:
    from panel_link import HOST, Connection, command, line_label, wand_command

BG, PAPER, INK, MUTED = "#f0f4f6", "#ffffff", "#122c3c", "#567080"
TEAL, TEAL2, PALE = "#006d66", "#005650", "#dff4ee"
RED, AMBER, EDGE = "#b72d3a", "#9c530e", "#d7e1e5"
FONT = "Ubuntu"
WAND_LABELS = {"init": "Initialize", "froth": "Froth", "clean": "Clean"}


def label(parent, text="", size=10, color=INK, bold=False, **kw):
    return tk.Label(
        parent,
        text=text,
        fg=color,
        bg=parent["bg"],
        anchor="w",
        font=(FONT, size, "bold" if bold else "normal"),
        **kw,
    )


def button(parent, text, callback, color=BG, fg=INK, **kw):
    return tk.Button(
        parent,
        text=text,
        command=callback,
        bg=color,
        fg=fg,
        relief="flat",
        activebackground=TEAL2 if color == TEAL else "#dde8ec",
        activeforeground="white" if color == TEAL else INK,
        borderwidth=0,
        padx=12,
        pady=8,
        font=(FONT, 10, "bold"),
        cursor="hand2",
        disabledforeground="#788f99",
        **kw,
    )


def card(parent):
    return tk.Frame(parent, bg=PAPER, highlightthickness=1, highlightbackground=EDGE)


class Panel:
    def __init__(self, root):
        self.root = root
        root.title("Barns  ·  Dispenser and steam wand")
        root.configure(bg=BG)
        root.geometry("1000x742")
        root.minsize(908, 700)
        root.protocol("WM_DELETE_WINDOW", self.close)
        style = ttk.Style()
        style.theme_use("clam")
        style.configure(
            "TCombobox", padding=6, arrowsize=15, bordercolor=EDGE, lightcolor=EDGE, darkcolor=EDGE
        )
        style.map(
            "TCombobox", fieldbackground=[("readonly", PAPER)], foreground=[("readonly", INK)]
        )
        root.option_add("*TCombobox*Listbox.font", (FONT, 11))
        self.link = None
        self.connected = self.manual = self.switching = self.waiting = False
        self.review = self.abort_sent = False
        self.last_wand = self.wand_recent = 0
        self.wand = {}
        self.wand_review = False
        self.wand_mode = "init"
        self.last_wand_status = None
        self.refresh_pending = False
        self.busy = ""
        self.state = {}
        self.pages = {}
        self.recent = self.refreshed = 0
        self.last_phase = self.last_issue = self.last_status = None
        self.mode = "dispense"
        self.vars = {
            k: tk.StringVar(value=v)
            for k, v in {
                "line": "Sauce4",
                "grams": "100",
                "slow": "90",
                "soft": "98",
                "timeout": "20",
                "speed": "LOW",
                "trigger_time": "1",
                "rinse_time": "1",
                "init_time": "1",
                "target": "65",
                "froth_time": "20",
                "valve": "1",
                "steam": "2",
                "standby": "3",
            }.items()
        }
        self.fields = []
        self.metrics = {}
        self.badges = {}
        self.layout()
        self.show_mode("dispense")
        self.log("Connect to read the dispenser. Manual controls start off.")
        self.tick()

    def layout(self):
        top = tk.Frame(self.root, bg=INK, padx=23, pady=13)
        top.pack(fill="x")
        icon = tk.Canvas(top, width=37, height=38, bg=INK, highlightthickness=0)
        icon.pack(side="left", padx=(0, 12))
        icon.create_polygon(
            18, 1, 5, 17, 5, 31, 18, 38, 31, 31, 31, 17, fill="#60d9c4", smooth=True
        )
        icon.create_line(13, 24, 15, 28, 19, 29, fill=INK, width=2, smooth=True)
        label(top, "Barns", 16, "#66dfc8", True).pack(side="left")
        label(top, "  /  Dispenser & steam wand", 16, PAPER, True).pack(side="left")
        self.connect_btn = button(top, "Connect", self.toggle_connection, TEAL, PAPER)
        self.connect_btn.pack(side="right", padx=(14, 0))
        self.endpoint = label(top, f"Pi  ·  {HOST}", 10, "#d0e3ea")
        self.endpoint.pack(side="right")
        body = tk.Frame(self.root, bg=BG, padx=20, pady=14)
        body.pack(fill="both", expand=True)
        status = card(body)
        status.pack(fill="x")
        for i, (k, title) in enumerate(
            (
                ("nano", "Nano master"),
                ("mega", "Mega controller"),
                ("sauce", "Sauce scale"),
                ("milk", "Milk scale"),
                ("wand", "Steam wand"),
            )
        ):
            status.columnconfigure(i, weight=1, uniform="status")
            box = tk.Frame(status, bg=PAPER, padx=16, pady=10)
            box.grid(row=0, column=i, sticky="nsew")
            label(box, title, 10, MUTED).pack(fill="x")
            self.badges[k] = label(box, "●  Unknown", 11, MUTED, True)
            self.badges[k].pack(fill="x", pady=(3, 0))
        self.refresh_btn = button(status, "Refresh", lambda: self.refresh(True))
        self.refresh_btn.grid(row=0, column=5, padx=14)
        band = tk.Frame(body, bg=BG)
        band.pack(fill="x", pady=(10, 9))
        self.manual_var = tk.BooleanVar()
        self.manual_check = tk.Checkbutton(
            band,
            text="Manual control",
            variable=self.manual_var,
            command=self.change_mode,
            font=(FONT, 11, "bold"),
            bg=BG,
            activebackground=BG,
            fg=TEAL,
            highlightthickness=0,
            disabledforeground=MUTED,
        )
        self.manual_check.pack(side="left")
        self.notice = label(band, "", 10, MUTED)
        self.notice.pack(side="left", padx=10)
        self.fresh = label(band, "Offline", 10, MUTED)
        self.fresh.pack(side="right")
        main = tk.Frame(body, bg=BG)
        main.pack(fill="x")
        main.columnconfigure(0, weight=11, uniform="split")
        main.columnconfigure(1, weight=10, uniform="split")
        left, right = card(main), card(main)
        self.mega_box = right
        self.wand_box = card(main)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 7))
        right.grid(row=0, column=1, sticky="nsew", padx=(7, 0))
        for box in (left, right, self.wand_box):
            box.configure(padx=17, pady=15)
        tabs = tk.Frame(left, bg=BG)
        tabs.pack(fill="x")
        self.tabs = {}
        for name in ("dispense", "trigger", "rinse", "wand"):
            title = "Steam wand" if name == "wand" else name.title()
            tab = button(tabs, title, lambda n=name: self.show_mode(n))
            tab.pack(side="left", fill="x", expand=True)
            self.tabs[name] = tab
        self.run = button(left, "Dispense", self.start, TEAL, PAPER)
        self.run.pack(side="bottom", fill="x", pady=(14, 0))
        self.form = tk.Frame(left, bg=PAPER, height=226)
        self.form.pack(fill="both", expand=True, pady=(9, 0))
        self.form.grid_propagate(False)
        for c in (0, 1):
            self.form.columnconfigure(c, weight=1, uniform="inputs")
        heading = tk.Frame(right, bg=PAPER)
        heading.pack(fill="x")
        label(heading, "Controller", 13, INK, True).pack(side="left")
        self.state_text = label(heading, "Waiting", 11, MUTED, True)
        self.state_text.pack(side="right")
        grid = tk.Frame(right, bg=PAPER)
        grid.pack(fill="x", pady=(10, 5))
        for i, (k, title) in enumerate(
            (
                ("line", "Selected line"),
                ("phase", "Phase"),
                ("weight", "Recorded weight"),
                ("elapsed", "Elapsed"),
                ("speed", "Speed"),
                ("ids", "Last / next ID"),
            )
        ):
            r, c = divmod(i, 2)
            grid.columnconfigure(c, weight=1, uniform="metrics")
            cell = tk.Frame(grid, bg=PAPER)
            cell.grid(row=r, column=c, sticky="ew", pady=4)
            label(cell, title, 10, MUTED).pack(fill="x")
            self.metrics[k] = label(cell, "—", 12, INK, True)
            self.metrics[k].pack(fill="x")
        self.fault = label(right, "No reading yet", 10, MUTED, True, wraplength=372, justify="left")
        self.fault.pack(fill="x", pady=(4, 3))
        actions = tk.Frame(right, bg=PAPER)
        actions.pack(side="bottom", fill="x", pady=(12, 0))
        self.beep = button(actions, "Beep", lambda: self.send_action({"op": "beep"}))
        self.clear = button(actions, "Clear fault", self.clear_fault)
        self.abort = button(actions, "ABORT", self.abort_run, RED, PAPER)
        self.abort.configure(activebackground="#9f1f30", activeforeground=PAPER)
        for i, b in enumerate((self.beep, self.clear, self.abort)):
            b.pack(side="left", fill="x", expand=True, padx=(0, 7 if i < 2 else 0))
        self.wand_layout()
        history = card(body)
        history.pack(fill="both", expand=True, pady=(14, 0))
        bar = tk.Frame(history, bg=PAPER, padx=14, pady=6)
        bar.pack(fill="x")
        label(bar, "Activity", 11, INK, True).pack(side="left")
        button(bar, "Clear log", self.clear_log, PAPER, MUTED).pack(side="right")
        self.history = tk.Text(
            history,
            height=4,
            bg=PAPER,
            fg=INK,
            font=("Ubuntu Mono", 11),
            state="disabled",
            wrap="word",
            borderwidth=0,
            highlightthickness=0,
            padx=16,
            pady=4,
            spacing3=3,
        )
        scroll = ttk.Scrollbar(history, command=self.history.yview)
        self.history.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.history.pack(fill="both", expand=True)
        for tag, col in (("time", MUTED), ("ok", TEAL), ("bad", RED), ("info", INK)):
            self.history.tag_configure(tag, foreground=col)

    def wand_layout(self):
        box = self.wand_box
        head = tk.Frame(box, bg=PAPER)
        head.pack(fill="x")
        label(head, "Steam wand", 13, INK, True).pack(side="left")
        self.wand_state = label(head, "Waiting", 11, MUTED, True)
        self.wand_state.pack(side="right")
        label(box, "Temperature", 10, MUTED).pack(fill="x", pady=(14, 0))
        self.temperature = label(box, "—", 24, INK, True)
        self.temperature.pack(fill="x")
        self.sensor = label(box, "Thermocouple unchecked", 10, MUTED, True)
        self.sensor.pack(fill="x")
        self.wand_elapsed = label(box, "Recorded time   —", 11, INK)
        self.wand_elapsed.pack(fill="x", pady=(12, 6))
        self.wand_info = label(box, "", 10, MUTED, True, wraplength=370, justify="left")
        self.wand_info.pack(fill="x")
        actions = tk.Frame(box, bg=PAPER)
        actions.pack(side="bottom", fill="x")
        self.wand_clear = button(actions, "Clear wand", self.clear_wand)
        self.wand_abort = button(actions, "Abort", lambda: self.stop_wand("wand_abort"))
        self.wand_off = button(actions, "WAND OFF", lambda: self.stop_wand("wand_off"), RED, PAPER)
        self.wand_off.configure(activebackground="#9f1f30", activeforeground=PAPER)
        for i, b in enumerate((self.wand_clear, self.wand_abort, self.wand_off)):
            b.pack(side="left", fill="x", expand=True, padx=(0, 7 if i < 2 else 0))
        label(
            box,
            "Abort drives motors to standby. OFF disables outputs.",
            10,
            AMBER,
            wraplength=365,
            justify="left",
        ).pack(side="bottom", fill="x", pady=(4, 9))

    def wand_form(self):
        self.wand_tabs = {}
        choices = tk.Frame(self.form, bg=PAPER)
        choices.grid(row=0, columnspan=2, sticky="ew", pady=(4, 7))
        for key, title in WAND_LABELS.items():
            active = key == self.wand_mode
            b = button(
                choices,
                title,
                lambda k=key: self.choose_wand(k),
                TEAL if active else PAPER,
                PAPER if active else MUTED,
            )
            b.pack(side="left", fill="x", expand=True)
            self.wand_tabs[key] = b
        if self.wand_mode == "init":
            self.field("init_time", "Duration (s)", 1, wide=True)
            hint = (
                "Drives the wand mechanism for the selected time, then returns to powered standby."
            )
        elif self.wand_mode == "froth":
            self.field("target", "Target (°C)", 1)
            self.field("froth_time", "Timeout (s)", 1, 1)
            hint = "Requires a valid thermocouple reading. Runs until the target or timeout."
        else:
            self.field("valve", "Valve (s)", 1)
            self.field("steam", "Steam (s)", 1, 1)
            self.field("standby", "Standby (s)", 2)
            hint = "Cleaning can release steam, even at 0 s."
        clean = self.wand_mode == "clean"
        label(
            self.form,
            hint,
            10,
            AMBER if clean else MUTED,
            wraplength=175 if clean else 370,
            justify="left",
        ).grid(row=2, column=int(clean), columnspan=1 if clean else 2, sticky="w", padx=6, pady=8)

    def choose_wand(self, key):
        self.wand_mode = key
        self.show_mode("wand")

    def field(self, key, title, row, col=0, choices=None, wide=False):
        frame = tk.Frame(self.form, bg=PAPER)
        frame.grid(
            row=row,
            column=col,
            columnspan=2 if wide else 1,
            sticky="ew",
            padx=(0 if not col else 6, 0 if col or wide else 6),
            pady=(6, 5),
        )
        label(frame, title, 10, MUTED).pack(fill="x", pady=(0, 3))
        if choices:
            field = ttk.Combobox(
                frame,
                state="readonly",
                textvariable=self.vars[key],
                values=choices,
                font=(FONT, 11),
                height=11,
                width=12,
            )
            field.pack(fill="x")
            field.bind("<MouseWheel>", lambda e: "break")
            for seq in ("<Button-4>", "<Button-5>"):
                field.bind(seq, lambda e: "break")
        else:
            field = tk.Entry(
                frame,
                textvariable=self.vars[key],
                font=(FONT, 12),
                fg=INK,
                bg="#fafdfe",
                relief="flat",
                highlightthickness=1,
                highlightbackground=EDGE,
                highlightcolor=TEAL,
            )
            field.pack(fill="x", ipady=6)
        self.fields.append(field)

    def show_mode(self, mode):
        changed_device = (self.mode == "wand") != (mode == "wand")
        self.mode = mode
        for w in self.form.winfo_children():
            w.destroy()
        self.fields.clear()
        for k, b in self.tabs.items():
            b.configure(bg=PALE if k == mode else BG, fg=TEAL if k == mode else MUTED)
        if mode == "wand":
            self.mega_box.grid_remove()
            self.wand_box.grid(row=0, column=1, sticky="nsew", padx=(7, 0))
            self.wand_form()
            self.run.configure(
                text={
                    "init": "Initialize wand…",
                    "froth": "Start frothing…",
                    "clean": "Start cleaning…",
                }[self.wand_mode]
            )
        else:
            self.wand_box.grid_remove()
            self.mega_box.grid()
        if changed_device:
            self.refresh_selected()
        if mode in ("dispense", "trigger"):
            self.field(
                "line",
                "Ingredient line",
                0,
                choices=[line_label(i) for i in range(1, 23)],
                wide=True,
            )
        if mode == "dispense":
            self.field("grams", "Target (g)", 1)
            self.field("timeout", "Timeout (s)", 1, 1)
            self.field("slow", "Slowdown (%)", 2)
            self.field("soft", "Soft cutoff (%)", 2, 1)
        elif mode == "trigger":
            self.field("trigger_time", "Duration (s)", 1)
            self.field("speed", "Motor speed", 1, 1, choices=("LOW", "HIGH"))
            label(
                self.form,
                "Runs by time only. The scale does not stop this test.",
                10,
                AMBER,
                wraplength=360,
                justify="left",
            ).grid(row=2, columnspan=2, sticky="w", pady=9)
        elif mode == "rinse":
            self.field("rinse_time", "Rinse duration (s)", 0, wide=True)
            label(
                self.form,
                "The rinser always runs at HIGH speed.\nPosition the drain before starting.",
                11,
                AMBER,
                wraplength=360,
                justify="left",
            ).grid(row=1, columnspan=2, sticky="w", pady=12)
        if mode != "wand":
            self.run.configure(
                text={"dispense": "Dispense…", "trigger": "Run timed test…", "rinse": "Rinse…"}[
                    mode
                ]
            )
        self.controls()

    def clear_log(self):
        self.history.configure(state="normal")
        self.history.delete("1.0", "end")
        self.history.configure(state="disabled")

    def log(self, text, tag="info"):
        h = self.history
        h.configure(state="normal")
        h.insert("end", datetime.now().strftime("%H:%M:%S  "), "time")
        h.insert("end", text + "\n", tag)
        if int(h.index("end-1c").split(".")[0]) > 250:
            h.delete("1.0", "21.0")
        h.see("end")
        h.configure(state="disabled")

    def badge(self, key, text, ok=None):
        self.badges[key].configure(
            text="●  " + text, fg=MUTED if ok is None else TEAL if ok else AMBER
        )

    def reset_status(self, mega_only=False):
        self.recent = 0
        self.state = {}
        self.pages = {}
        for key in ("nano", "mega", "sauce", "milk"):
            self.badge(key, "Unknown")
        for v in self.metrics.values():
            v.configure(text="—")
        self.state_text.configure(text="Waiting", fg=MUTED)
        self.fault.configure(text="No reading yet", fg=MUTED)
        self.last_phase = self.last_status = None
        if not mega_only:
            self.last_wand = self.wand_recent = 0
            self.last_wand_status = None
            self.wand = {}
            self.badge("wand", "Unknown")
            self.wand_state.configure(text="Waiting", fg=MUTED)
            self.temperature.configure(text="—")
            self.sensor.configure(text="Thermocouple unchecked", fg=MUTED)
            self.wand_elapsed.configure(text="Recorded time   —")
            self.wand_info.configure(text="")

    def wand_snapshot(self, event):
        self.wand = v = event["value"]
        self.wand_review |= event.get("review", False)
        self.last_wand = time.monotonic()
        self.wand_recent = self.last_wand if "state" in v else 0
        self.wand_time = datetime.now().strftime("%H:%M:%S")
        state = v.get("state")
        name = v.get("state_text", "No reply")
        if v.get("gateway") is not None:
            self.badge("nano", "Online", True)
        elif not self.recent or time.monotonic() - self.recent >= 8:
            self.badge("nano", "No reply", False)
        ok = v.get("success", False)
        self.badge("wand", name, ok or state == 7)
        self.wand_state.configure(text=name, fg=TEAL if ok else MUTED if state == 7 else RED)
        valid = v.get("temperature_valid")
        reading = f"{v['temperature']:.1f} °C" if valid is True else "—"
        self.temperature.configure(text=reading)
        sensor = {True: "Valid", False: "Invalid / open", None: "Unverified"}[valid]
        self.sensor.configure(text="Thermocouple   ·   " + sensor, fg=TEAL if valid else AMBER)
        elapsed = v.get("elapsed")
        duration = f"{elapsed:.1f} s" if elapsed is not None else "—"
        self.wand_elapsed.configure(text="Recorded time   " + duration)
        if state == 7:
            info = "Outputs disabled. Clear wand to return to idle."
        elif not ok:
            info = (
                v.get("error", "No wand reply")
                if state is None
                else name + ". Inspect before clearing."
            )
        elif self.wand_review:
            info = "Inspect the wand before clearing."
        elif valid is not True:
            info = "Froth unavailable. Check the thermocouple."
        else:
            info = "Cycle in progress" if state == 1 else "Ready for a wand test"
        self.wand_info.configure(
            text=info, fg=TEAL if ok and valid and not self.wand_review else AMBER
        )
        status = (name, v.get("error"), sensor, v.get("sensor_error"))
        if status != self.last_wand_status:
            detail = v.get("sensor_error") or (reading if valid else sensor)
            self.log(
                f"Wand  ·  {name}  ·  {detail if state is not None else info}",
                "ok" if ok and valid else "bad",
            )
            self.last_wand_status = status

    def wand_available(self):
        return (
            self.connected
            and self.manual
            and not self.switching
            and self.mode == "wand"
            and not self.busy
            and not self.abort_sent
            and bool(self.wand_recent)
            and time.monotonic() - self.wand_recent < 8
            and self.wand.get("state") != 1
        )

    def wand_ready(self):
        return (
            self.wand_available()
            and self.wand.get("success")
            and self.wand.get("state") == 0
            and not self.wand_review
            and (self.wand_mode != "froth" or self.wand.get("temperature_valid") is True)
        )

    def controls(self):
        fresh = self.connected and time.monotonic() - self.recent < 8 and bool(self.pages)
        active = self.state.get("state") == 1
        busy = bool(self.busy) or self.abort_sent
        operator = self.connected and self.manual and not self.switching
        avail = operator and fresh and not active and not busy
        ready = (
            avail
            and self.state.get("success")
            and self.state.get("state") == 0
            and self.pages["3"]["enabled"]
            and self.pages["3"]["firmware"] == 0x0300
            and not self.review
        )

        def enable(widget, value):
            mode = "normal" if value else "disabled"
            if str(widget.cget("state")) != mode:
                widget.configure(state=mode)

        wand = self.mode == "wand"
        start = self.wand_ready() if wand else ready
        stop = operator and not self.abort_sent
        enable(self.run, start)
        enable(self.beep, not wand and ready)
        enable(self.clear, not wand and avail)
        enable(self.abort, not wand and stop)
        enable(self.wand_clear, self.wand_available())
        enable(self.wand_off, wand and stop)
        enable(
            self.wand_abort,
            wand
            and stop
            and self.wand.get("state") == 1
            and time.monotonic() - self.wand_recent < 8,
        )
        if wand:
            for b in self.wand_tabs.values():
                enable(b, not busy)
        enable(self.refresh_btn, self.connected and not self.waiting)
        enable(self.manual_check, self.connected and not busy and not self.switching)
        enable(self.connect_btn, not busy and (not self.link or self.connected))
        for b in self.tabs.values():
            enable(b, not busy)
        for w in self.fields:
            state = "disabled" if busy else "readonly" if isinstance(w, ttk.Combobox) else "normal"
            if str(w.cget("state")) != state:
                w.configure(state=state)
        review = self.wand_review if wand else self.review
        notice = (
            ("Inspect the wand before clearing." if wand else "Inspect delivery before clearing.")
            if review
            else "Keep automatic orders paused throughout this test."
            if self.manual
            else "Read only. Pause automatic orders before testing."
        )
        self.notice.configure(text=notice, fg=AMBER if self.manual or review else MUTED)
        recent = self.wand_recent if wand else self.recent
        age = (
            "Offline"
            if not self.connected
            else "Waiting for status"
            if not recent
            else (
                "Updated " + str(int(time.monotonic() - recent)) + " s ago"
                if time.monotonic() - recent < 8
                else "Last check · " + (self.wand_time if wand else self.sample_time)
            )
        )
        self.fresh.configure(text=age)
        for b, on, color in (
            (self.run, start, TEAL),
            (self.abort, stop and not wand, RED),
            (self.wand_off, stop and wand, RED),
        ):
            expected = color if on else "#e3eaed"
            if b.cget("bg") != expected:
                b.configure(bg=expected)

    def toggle_connection(self):
        if self.connected:
            self.disconnect()
        elif not self.link:
            self.connect()

    def connect(self, password=None):
        if self.link:
            return
        self.connect_btn.configure(text="Connecting…", state="disabled")
        self.link = Connection(password)
        self.link.start()

    def disconnect(self, error=None):
        if self.busy or self.abort_sent:
            if self.mode == "wand":
                self.wand_review = True
            else:
                self.review = True
            self.log(
                "Connection lost during an operation. Inspect the machine. Stop is unconfirmed.",
                "bad",
            )
        if self.link:
            self.link.exit.set()
        self.link = None
        self.refresh_pending = False
        self.connected = self.manual = self.switching = self.waiting = self.abort_sent = False
        self.busy = ""
        self.manual_var.set(False)
        self.endpoint.configure(text=f"Pi  ·  {HOST}")
        self.connect_btn.configure(text="Connect", state="normal")
        self.reset_status()
        self.log(error or "Disconnected.", "bad" if error else "info")
        self.controls()

    def change_mode(self):
        arm = self.manual_var.get()
        if arm and not messagebox.askokcancel(
            "Enable manual tests?",
            "Pause all automatic orders and leave the manual buttons released.\n\n"
            "This panel cannot block orders from other controllers. Confirm they are paused.",
            default="cancel",
            parent=self.root,
        ):
            self.manual_var.set(False)
            return
        if self.link and self.connected:
            self.switching = True
            self.link.send("arm" if arm else "release")
            self.controls()

    def refresh_selected(self):
        if self.waiting:
            self.refresh_pending = True
        else:
            self.refresh(wand=self.mode == "wand", mega=self.mode != "wand")

    def refresh(self, wand=False, mega=True):
        if self.connected and not self.waiting:
            self.waiting = True
            self.refreshed = time.monotonic()
            self.link.send("refresh", wand=wand, mega=mega)
            if wand and not self.last_wand:
                self.badge("wand", "Checking…")

    def send_action(self, request):
        if (
            self.mode == "wand"
            or not self.connected
            or not self.manual
            or self.busy
            or self.abort_sent
        ):
            return
        if time.monotonic() - self.recent >= 8 or self.state.get("state") == 1:
            self.log("Refresh and check the controller before starting.", "bad")
            self.refresh()
            return
        if request["op"] != "clear" and (self.review or not self.state.get("success")):
            return
        self.busy = request["op"]
        details = {
            "grams": "g",
            "timeout": "s limit",
            "seconds": "s",
            "slow": "% slow",
            "soft": "% cutoff",
        }
        values = [request.get("line", "")]
        values.extend(f"{request[k]:g} {unit}" for k, unit in details.items() if k in request)
        if "high" in request:
            values.append("HIGH" if request["high"] else "LOW")
        self.log("  ·  ".join([self.busy.title() + " requested"] + [v for v in values if v]))
        self.link.send(**request)
        self.controls()

    def start(self):
        values = {k: v.get() for k, v in self.vars.items()}
        if self.mode == "wand":
            self.start_wand(values)
            return
        values["seconds"] = values.get(self.mode + "_time", "")
        try:
            request = command(self.mode, values["line"], values)
        except ValueError as e:
            messagebox.showerror("Check the values", str(e), parent=self.root)
            return
        if self.mode == "dispense":
            scale = self.pages.get("4", {})
            key = "sauce" if request["line"].startswith("Sauce") else "milk"
            if scale.get(key) not in (0, 1, 9) or scale.get("issue"):
                messagebox.showwarning(
                    "Check scale",
                    "Refresh the scale status and resolve its issue first.",
                    parent=self.root,
                )
                return
            text = (
                "{line}  ·  {grams:g} g\nSlowdown {slow:g}%  ·  Soft cutoff {soft:g}%\n"
                "Timeout {timeout:g} s plus up to 3 s at LOW."
            ).format(**request)
        elif self.mode == "trigger":
            speed = "HIGH" if request["high"] else "LOW"
            text = (
                "{line}  ·  {seconds:g} s".format(**request)
                + f" at {speed} speed.\nNo weight cutoff."
            )
        else:
            text = "Rinser  ·  {seconds:g} s at HIGH speed.".format(**request)
        if messagebox.askokcancel(
            "Start motor?",
            text + "\n\nCheck the container or drain and keep clear of moving parts.",
            default="cancel",
            parent=self.root,
        ):
            self.send_action(request)

    def start_wand(self, values):
        if not self.wand_ready():
            return
        try:
            request = wand_command(self.wand_mode, values)
        except ValueError as e:
            messagebox.showerror("Check wand settings", str(e), parent=self.root)
            return
        details = {
            "init": "Initialize for {seconds:g} s",
            "froth": "Froth to {target:g} °C  ·  Timeout {timeout:g} s",
            "clean": "Clean  ·  Valve {valve:g} s  ·  Steam {steam:g} s  ·  Standby {standby:g} s",
        }[self.wand_mode].format(**request)
        if request.get("steam") == 0:
            details += "\nThe steam solenoid still switches on briefly at 0 s."
        if messagebox.askokcancel(
            "Start steam wand?",
            details
            + "\n\nCheck the wand and container or drain. Keep clear of steam and moving parts.",
            default="cancel",
            parent=self.root,
        ):
            self.send_wand(request, details)

    def clear_wand(self):
        if messagebox.askokcancel(
            "Clear wand state?",
            "Inspect the wand first. Clear resets its fault and recorded time and returns it to idle.",
            default="cancel",
            parent=self.root,
        ):
            self.send_wand({"op": "wand_clear"}, "Clear")

    def send_wand(self, request, details):
        # The panel may receive newer status while the confirmation dialog is open.
        if not (self.wand_available() if request["op"] == "wand_clear" else self.wand_ready()):
            self.log("Wand state changed. Check the current reading before starting.", "bad")
            self.refresh_selected()
            return
        self.busy = request["op"]
        self.log("Wand request  ·  " + details)
        self.link.send(**request)
        self.controls()

    def stop_wand(self, op):
        if self.mode == "wand" and self.connected and self.manual and not self.abort_sent:
            self.abort_sent = True
            self.link.send(op)
            action = "OFF" if op == "wand_off" else "abort to powered standby"
            self.log(f"Wand {action} requested. Waiting for confirmation.", "bad")
            self.controls()

    def clear_fault(self):
        if messagebox.askokcancel(
            "Clear controller state?",
            "Inspect the cup and resolve the fault first. Clear resets the controller and discards the recorded result.",
            default="cancel",
            parent=self.root,
        ):
            self.send_action({"op": "clear"})

    def abort_run(self):
        if self.mode != "wand" and self.connected and self.manual and not self.abort_sent:
            self.abort_sent = True
            self.link.send("abort")
            self.log("Abort requested. Waiting for confirmation.", "bad")
            self.controls()

    def set_state(self, state):
        self.state = state
        self.state_text.configure(text=state["state_text"], fg=TEAL if state["success"] else RED)
        self.badge("mega", state["state_text"], state["success"])
        self.badge("nano", "Online", True)
        self.metrics["line"].configure(text=line_label(state["channel"]))
        self.metrics["phase"].configure(text=state["phase_text"])
        phase = (state["state"], state["phase"], state["channel"], state["command_error"])
        if phase != self.last_phase:
            self.log(
                "  ·  ".join(
                    dict.fromkeys(
                        [state["state_text"], state["phase_text"]]
                        + ([line_label(state["channel"])] if state["channel"] else [])
                        + ([state["command_text"]] if state["command_error"] else [])
                    )
                ),
                "ok" if state["success"] else "bad",
            )
            self.last_phase = phase
        if not state["success"]:
            self.fault.configure(text=state["error"], fg=RED)

    def snapshot(self, e):
        self.set_state(e["state"])
        self.pages = p = e["pages"]
        self.recent = time.monotonic()
        self.sample_time = datetime.now().strftime("%H:%M:%S")
        self.review = self.review or e["review"]
        s = p["4"]
        for k in ("milk", "sauce"):
            self.badge(k, s[k + "_text"], s[k] in (1, 8, 9))
        self.metrics["weight"].configure(
            text=f"{p['1']['recorded_weight']:.1f} g" if s["weight_valid"] else "—"
        )
        self.metrics["elapsed"].configure(text=f"{p['1']['elapsed']:.1f} s")
        self.metrics["speed"].configure(
            text="LOW · extension" if s["extension"] else "HIGH" if s["high"] else "LOW"
        )
        self.metrics["ids"].configure(text=f"{p['2']['last_id']}  /  {p['2']['next_id']}")
        trouble = []
        if not self.state["success"]:
            trouble.append(self.state["error"])
        if s["issue"]:
            trouble.append(s["issue_text"])
        if p["3"]["firmware"] != 0x300 or not p["3"]["enabled"]:
            trouble.append("Firmware mismatch or outputs disabled")
        text = " · ".join(trouble) or "No fault  ·  Outputs enabled"
        self.fault.configure(text=text, fg=RED if trouble else TEAL)
        status = (s["milk"], s["sauce"], s["issue"], s["extension"], p["3"]["enabled"])
        if status != self.last_status:
            self.log(
                f"Sauce scale {s['sauce_text']}  ·  Milk scale {s['milk_text']}  ·  {text}",
                "bad" if trouble else "info",
            )
            self.last_status = status
        self.last_issue = None

    def event(self, e):
        kind = e["kind"]
        if kind == "ready":
            self.connected = True
            self.connect_btn.configure(text="Disconnect")
            self.endpoint.configure(text=f"Pi connected  ·  {HOST}")
            self.log("Connected to the Raspberry Pi over SSH.", "ok")
            self.refresh(True)
        elif kind == "password":
            self.link = None
            self.connect_btn.configure(text="Connect", state="normal")
            value = simpledialog.askstring(
                "Connect to Raspberry Pi",
                f"SSH password for barnspi@{HOST}",
                parent=self.root,
                show="•",
            )
            if value:
                self.connect(value)
        elif kind == "lost":
            self.disconnect(e["error"])
        elif kind == "mode":
            self.recent = self.wand_recent = self.refreshed = 0
            self.manual = e["armed"]
            self.switching = False
            self.manual_var.set(self.manual)
            self.log(
                "Manual control enabled. Keep orders paused." if self.manual else "Read-only mode."
            )
            self.refresh_selected()
        elif kind == "refresh_done":
            self.waiting = False
            if self.refresh_pending:
                self.refresh_pending = False
                self.refresh_selected()
        elif kind == "unavailable":
            self.reset_status(mega_only=True)
            self.badge("nano", "Online" if e["nano"] else "No reply", e["nano"])
            self.badge("mega", "No reply", False)
            self.fault.configure(text=e["error"] or "Status unavailable", fg=RED)
            if self.last_issue != e["error"]:
                self.log("Controller status unavailable  ·  " + str(e["error"]), "bad")
            self.last_issue = e["error"]
        elif kind == "state":
            self.set_state(e["value"])
        elif kind == "snapshot":
            self.snapshot(e)
        elif kind == "wand":
            self.wand_snapshot(e)
        elif kind == "protect":
            self.abort_sent = True
            self.log(e["error"], "bad")
        elif kind in ("result", "refused"):
            op = e["op"]
            if op in ("abort", "wand_abort", "wand_off"):
                self.abort_sent = False
            elif op == self.busy:
                self.busy = ""
            if kind == "refused":
                self.manual_var.set(self.manual)
                self.switching = False
                self.log(e["error"], "bad")
            else:
                v = e["value"]
                success = v.get("success") and v.get("completed")
                if op.startswith("wand_"):
                    if success and op == "wand_clear":
                        self.wand_review = False
                    self.wand_review |= e["review"]
                else:
                    if success and op == "clear":
                        self.review = False
                    self.review |= e["review"]
                detail = v.get("error", "Outcome unknown")
                if success:
                    detail = "Confirmed"
                    if op == "dispense":
                        detail += f"  ·  {v['weight']:.1f} g in {v['elapsed']:.1f} s"
                self.log(
                    op.replace("_", " ").title() + "  ·  " + detail, "ok" if success else "bad"
                )
            if self.mode == "wand":
                self.wand_recent = 0
            else:
                self.recent = 0
            self.refreshed = 0
            self.refresh_selected()
        self.controls()

    def tick(self):
        if self.link:
            self.link.last_ui = time.monotonic()
            while self.link and not self.link.events.empty():
                self.event(self.link.events.get_nowait())
            if self.connected:
                wand = self.mode == "wand"
                cadence = 0.75 if self.busy else 2 if wand else 5
                if self.manual and time.monotonic() - self.refreshed >= cadence:
                    if wand:
                        self.refresh(wand=True, mega=False)
                    else:
                        self.refresh(not self.busy and time.monotonic() - self.last_wand > 30)
        self.controls()
        self.root.after(120, self.tick)

    def close(self):
        if self.busy or self.abort_sent:
            messagebox.showwarning(
                "Operation in progress",
                "Wait for completion or press "
                + ("WAND OFF" if self.mode == "wand" else "ABORT")
                + " before closing.",
                parent=self.root,
            )
            return
        if self.link:
            self.link.exit.set()
        self.root.destroy()


if __name__ == "__main__":
    window = tk.Tk()
    app = Panel(window)
    window.after(150, app.connect)
    window.mainloop()
