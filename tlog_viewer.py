#!/usr/bin/env python3
"""
MAVLink TLog Viewer - decode and browse every MAVLink message in a .tlog.

GUI (default):   tlog_viewer [file.tlog]
Command line:    tlog_viewer --cli file.tlog [--type HEARTBEAT,ATTITUDE] [--full]
                 tlog_viewer --stats file.tlog
                 tlog_viewer --csv out.csv file.tlog

Runs on Windows and Linux with only the Python standard library
(tkinter for the GUI). MAVLink definitions are read from the XML files in
./definitions, so new dialects can be dropped in without regenerating code.
"""

import argparse
import csv
import datetime
import os
import sys
from collections import Counter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from mavlink_defs import available_dialects, load_dialect  # noqa: E402
from tlog_parser import CRC_OK, format_value, parse_file  # noqa: E402

APP_NAME = "MAVLink TLog Viewer"
VERSION = "1.0.0"
MAX_ROWS = 250_000  # rows shown in the table at once (refine filter beyond)


def fmt_time(ts_us):
    if not ts_us:
        return ""
    try:
        return datetime.datetime.fromtimestamp(ts_us / 1e6).strftime(
            "%Y-%m-%d %H:%M:%S.%f")[:-3]
    except (OverflowError, OSError, ValueError):
        return str(ts_us)


def field_rows(frame, dialect):
    """(name, value, units, type, meaning, description) for each field."""
    rows = []
    decoded = frame.decode(dialect)
    ctx = {f.name: v for f, v in decoded}
    for f, v in decoded:
        meaning = dialect.describe_value(f, v, ctx)
        if not meaning and f.display == "bitmask" and isinstance(v, int):
            meaning = "0x%X" % v
        rows.append((f.name, format_value(v), f.units, f.type,
                     meaning, f.description))
    return rows


def hex_dump(raw, start=0):
    lines = []
    for i in range(0, len(raw), 16):
        chunk = raw[i:i + 16]
        hx = " ".join("%02X" % b for b in chunk)
        asc = "".join(chr(b) if 32 <= b < 127 else "." for b in chunk)
        lines.append("%06X  %-47s  %s" % (start + i, hx, asc))
    return "\n".join(lines)


def frame_breakdown(fr):
    """Byte-level description of the packet per the serialization spec."""
    r = fr.raw
    out = []
    if fr.version == 1:
        out.append("MAVLink 1 packet, %d bytes" % len(r))
        out.append("  [0]      magic        0x%02X" % r[0])
        out.append("  [1]      len          %d" % r[1])
        out.append("  [2]      seq          %d" % r[2])
        out.append("  [3]      sysid        %d" % r[3])
        out.append("  [4]      compid       %d" % r[4])
        out.append("  [5]      msgid        %d" % r[5])
        p0 = 6
    else:
        out.append("MAVLink 2 packet, %d bytes" % len(r))
        out.append("  [0]      magic        0x%02X" % r[0])
        out.append("  [1]      len          %d" % r[1])
        out.append("  [2]      incompat     0x%02X%s" % (
            r[2], "  (SIGNED)" if r[2] & 1 else ""))
        out.append("  [3]      compat       0x%02X" % r[3])
        out.append("  [4]      seq          %d" % r[4])
        out.append("  [5]      sysid        %d" % r[5])
        out.append("  [6]      compid       %d" % r[6])
        out.append("  [7..9]   msgid        %d" % fr.msgid)
        p0 = 10
    p1 = p0 + fr.length
    full = fr.msgdef.wire_length if fr.msgdef else fr.length
    trunc = ""
    if fr.msgdef and fr.version == 2 and fr.length < full:
        trunc = "  (truncated from %d: trailing zeros removed)" % full
    out.append("  [%d..%d]  payload      %d bytes%s" % (p0, p1 - 1, fr.length, trunc))
    out.append("  [%d..%d]  checksum     0x%04X  %s%s" % (
        p1, p1 + 1, fr.crc, fr.crc_status,
        ("  (CRC_EXTRA=%d)" % fr.msgdef.crc_extra) if fr.msgdef else ""))
    if fr.signature:
        link, ts, sig = fr.signature
        out.append("  [%d..%d] signature   link_id=%d timestamp=%d sig=%s" % (
            p1 + 2, p1 + 14, link, ts, sig.hex()))
    if fr.msgdef:
        out.append("")
        out.append("Payload wire layout (fields reordered by size, extensions last):")
        for f in fr.msgdef.wire_fields:
            present = f.offset < fr.length
            out.append("  +%-4d %-10s %-28s%s%s" % (
                f.offset, f.type, f.name,
                "  [ext]" if f.is_extension else "",
                "" if present else "  (not sent, = 0)"))
    out.append("")
    out.append("Raw bytes:")
    out.append(hex_dump(r))
    return "\n".join(out)


# --------------------------------------------------------------------- CLI

def _attach_windows_console():
    """A --windowed (GUI) exe on Windows has no stdout; borrow the console
    of the shell that launched it so --cli / --stats output is visible."""
    if sys.platform != "win32" or sys.stdout is not None:
        return
    try:
        import ctypes
        if ctypes.windll.kernel32.AttachConsole(-1):
            sys.stdout = open("CONOUT$", "w", encoding="utf-8", errors="replace")
            sys.stderr = sys.stdout
            print()
    except Exception:  # noqa: BLE001
        pass


def run_cli(args):
    _attach_windows_console()
    dialect = load_dialect(args.dialect)
    frames, stats = parse_file(args.file, dialect)
    types = set(t.strip().upper() for t in args.type.split(",")) if args.type else None
    if args.stats:
        print(args.file)
        print(stats)
        if frames:
            print("Start: %s   End: %s   Duration: %.1f s" % (
                fmt_time(frames[0].timestamp), fmt_time(frames[-1].timestamp),
                (frames[-1].timestamp - frames[0].timestamp) / 1e6))
        print()
        c = Counter((f.msgid, f.name) for f in frames)
        print("%-6s %-36s %8s" % ("ID", "Message", "Count"))
        for (mid, name), n in sorted(c.items()):
            print("%-6d %-36s %8d" % (mid, name, n))
        return 0
    if args.csv:
        with open(args.csv, "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["index", "time", "timestamp_us", "version", "sysid",
                        "compid", "seq", "msgid", "name", "crc", "fields"])
            for fr in frames:
                if types and fr.name not in types:
                    continue
                w.writerow([fr.index, fmt_time(fr.timestamp), fr.timestamp,
                            fr.version, fr.sysid, fr.compid, fr.seq, fr.msgid,
                            fr.name, fr.crc_status,
                            "; ".join("%s=%s" % (f.name, format_value(v))
                                      for f, v in fr.decode(dialect))])
        print("Wrote %s" % args.csv)
        print(stats)
        return 0
    try:
        for fr in frames:
            if types and fr.name not in types:
                continue
            crc = "" if fr.crc_status == CRC_OK else "  [CRC %s]" % fr.crc_status
            print("%6d %s  v%d %3d/%-3d seq=%-3d %s (%d)%s" % (
                fr.index, fmt_time(fr.timestamp), fr.version, fr.sysid,
                fr.compid, fr.seq, fr.name, fr.msgid, crc))
            if args.full:
                for name, val, units, _t, meaning, _d in field_rows(fr, dialect):
                    print("        %-34s %s%s%s" % (
                        name, val, (" " + units) if units else "",
                        ("   <" + meaning + ">") if meaning else ""))
            else:
                print("        " + fr.summary(dialect, 400))
        print(stats, file=sys.stderr)
    except BrokenPipeError:
        pass
    return 0


# --------------------------------------------------------------------- GUI

def run_gui(path=None, dialect_name="ardupilotmega"):
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk

    class App:
        def __init__(self, root):
            self.root = root
            self.dialect_name = tk.StringVar(value=dialect_name)
            self.dialect = load_dialect(dialect_name)
            self.frames = []
            self.stats = None
            self.path = None
            self.visible = []
            self.type_names = []
            self._insert_job = None

            root.title(APP_NAME)
            root.geometry("1400x850")
            root.minsize(900, 500)
            self._build_menu()
            self._build_toolbar()
            self._build_body()
            self.status = tk.StringVar(value="Open a .tlog file (File > Open, or Ctrl+O)")
            ttk.Label(root, textvariable=self.status, anchor="w",
                      relief="sunken", padding=(6, 2)).pack(side="bottom", fill="x")
            root.bind("<Control-o>", lambda e: self.open_dialog())
            root.bind("<Control-f>", lambda e: self.search_entry.focus_set())

        # ---- layout
        def _build_menu(self):
            m = tk.Menu(self.root)
            fm = tk.Menu(m, tearoff=0)
            fm.add_command(label="Open...", accelerator="Ctrl+O", command=self.open_dialog)
            fm.add_command(label="Reload", command=lambda: self.path and self.load(self.path))
            fm.add_command(label="Export visible to CSV...", command=self.export_csv)
            fm.add_separator()
            fm.add_command(label="Exit", command=self.root.destroy)
            m.add_cascade(label="File", menu=fm)
            dm = tk.Menu(m, tearoff=0)
            for d in available_dialects():
                dm.add_radiobutton(label=d, value=d, variable=self.dialect_name,
                                   command=self.change_dialect)
            m.add_cascade(label="Dialect", menu=dm)
            hm = tk.Menu(m, tearoff=0)
            hm.add_command(label="About", command=lambda: messagebox.showinfo(
                APP_NAME, "%s %s\n\nDecodes MAVLink 1/2 frames from telemetry logs "
                "using the MAVLink XML definitions.\n\nDialect: %s\nFiles: %s" % (
                    APP_NAME, VERSION, self.dialect_name.get(),
                    ", ".join(self.dialect.files))))
            m.add_cascade(label="Help", menu=hm)
            self.root.config(menu=m)

        def _build_toolbar(self):
            tb = ttk.Frame(self.root, padding=4)
            tb.pack(side="top", fill="x")
            ttk.Button(tb, text="Open...", command=self.open_dialog).pack(side="left")
            ttk.Label(tb, text="   Search:").pack(side="left")
            self.search = tk.StringVar()
            self.search_entry = ttk.Entry(tb, textvariable=self.search, width=40)
            self.search_entry.pack(side="left")
            self.search_entry.bind("<Return>", lambda e: self.apply_filter())
            ttk.Label(tb, text="  SysID:").pack(side="left")
            self.sysid = tk.StringVar()
            e = ttk.Entry(tb, textvariable=self.sysid, width=5)
            e.pack(side="left")
            e.bind("<Return>", lambda ev: self.apply_filter())
            ttk.Label(tb, text=" CompID:").pack(side="left")
            self.compid = tk.StringVar()
            e = ttk.Entry(tb, textvariable=self.compid, width=5)
            e.pack(side="left")
            e.bind("<Return>", lambda ev: self.apply_filter())
            self.bad_only = tk.BooleanVar()
            ttk.Checkbutton(tb, text="CRC errors only", variable=self.bad_only,
                            command=self.apply_filter).pack(side="left", padx=8)
            ttk.Button(tb, text="Apply", command=self.apply_filter).pack(side="left")
            ttk.Button(tb, text="Clear", command=self.clear_filter).pack(side="left", padx=4)

        def _build_body(self):
            outer = ttk.PanedWindow(self.root, orient="horizontal")
            outer.pack(fill="both", expand=True)

            # left: message types
            left = ttk.Frame(outer, padding=(4, 0))
            ttk.Label(left, text="Message types (select to filter)").pack(anchor="w")
            lf = ttk.Frame(left)
            lf.pack(fill="both", expand=True)
            self.types_tree = ttk.Treeview(lf, columns=("id", "count"),
                                           show="tree headings", selectmode="extended")
            self.types_tree.heading("#0", text="Name")
            self.types_tree.heading("id", text="ID")
            self.types_tree.heading("count", text="Count")
            self.types_tree.column("#0", width=210)
            self.types_tree.column("id", width=50, anchor="e")
            self.types_tree.column("count", width=60, anchor="e")
            sb = ttk.Scrollbar(lf, command=self.types_tree.yview)
            self.types_tree.configure(yscrollcommand=sb.set)
            self.types_tree.pack(side="left", fill="both", expand=True)
            sb.pack(side="right", fill="y")
            self.types_tree.bind("<<TreeviewSelect>>", lambda e: self.apply_filter())
            ttk.Button(left, text="Show all types",
                       command=lambda: self.types_tree.selection_set(())).pack(fill="x", pady=2)
            outer.add(left, weight=0)

            # right: messages + details
            right = ttk.PanedWindow(outer, orient="vertical")
            outer.add(right, weight=1)

            mf = ttk.Frame(right)
            cols = ("idx", "time", "dt", "ver", "src", "seq", "name", "id", "len", "crc", "summary")
            self.msg_tree = ttk.Treeview(mf, columns=cols, show="headings", selectmode="browse")
            spec = [("idx", "#", 60, "e"), ("time", "Time", 170, "w"),
                    ("dt", "+sec", 75, "e"), ("ver", "Ver", 35, "center"),
                    ("src", "Sys/Comp", 70, "center"), ("seq", "Seq", 40, "e"),
                    ("name", "Message", 190, "w"), ("id", "ID", 50, "e"),
                    ("len", "Len", 40, "e"), ("crc", "CRC", 60, "center"),
                    ("summary", "Fields", 700, "w")]
            for c, t, w, a in spec:
                self.msg_tree.heading(c, text=t)
                self.msg_tree.column(c, width=w, anchor=a, stretch=(c == "summary"))
            self.msg_tree.tag_configure("bad", background="#ffd0d0")
            self.msg_tree.tag_configure("unknown", background="#fff2c0")
            ys = ttk.Scrollbar(mf, command=self.msg_tree.yview)
            xs = ttk.Scrollbar(mf, orient="horizontal", command=self.msg_tree.xview)
            self.msg_tree.configure(yscrollcommand=ys.set, xscrollcommand=xs.set)
            self.msg_tree.grid(row=0, column=0, sticky="nsew")
            ys.grid(row=0, column=1, sticky="ns")
            xs.grid(row=1, column=0, sticky="ew")
            mf.rowconfigure(0, weight=1)
            mf.columnconfigure(0, weight=1)
            self.msg_tree.bind("<<TreeviewSelect>>", self.on_select)
            right.add(mf, weight=3)

            nb = ttk.Notebook(right)
            ff = ttk.Frame(nb)
            fcols = ("value", "units", "type", "meaning", "desc")
            self.field_tree = ttk.Treeview(ff, columns=fcols, show="tree headings")
            self.field_tree.heading("#0", text="Field")
            self.field_tree.column("#0", width=230)
            for c, t, w in [("value", "Value", 220), ("units", "Units", 70),
                            ("type", "Type", 90), ("meaning", "Meaning", 280),
                            ("desc", "Description", 600)]:
                self.field_tree.heading(c, text=t)
                self.field_tree.column(c, width=w, stretch=(c == "desc"))
            fys = ttk.Scrollbar(ff, command=self.field_tree.yview)
            self.field_tree.configure(yscrollcommand=fys.set)
            self.field_tree.pack(side="left", fill="both", expand=True)
            fys.pack(side="right", fill="y")
            nb.add(ff, text="Decoded fields")

            rf = ttk.Frame(nb)
            self.raw_text = tk.Text(rf, font=("Courier New", 10), wrap="none")
            rys = ttk.Scrollbar(rf, command=self.raw_text.yview)
            self.raw_text.configure(yscrollcommand=rys.set)
            self.raw_text.pack(side="left", fill="both", expand=True)
            rys.pack(side="right", fill="y")
            nb.add(rf, text="Packet / raw bytes")
            right.add(nb, weight=2)

        # ---- actions
        def open_dialog(self):
            p = filedialog.askopenfilename(
                title="Open telemetry log",
                filetypes=[("MAVLink telemetry log", "*.tlog"),
                           ("Raw MAVLink", "*.bin *.raw *.mavlink"),
                           ("All files", "*.*")])
            if p:
                self.load(p)

        def change_dialect(self):
            try:
                self.dialect = load_dialect(self.dialect_name.get())
            except Exception as e:  # noqa: BLE001
                messagebox.showerror(APP_NAME, "Could not load dialect:\n%s" % e)
                return
            if self.path:
                self.load(self.path)

        def load(self, path):
            self.status.set("Loading %s ..." % path)
            self.root.config(cursor="watch")
            self.root.update_idletasks()

            def prog(pos, total):
                self.status.set("Parsing %s ... %d%%" % (os.path.basename(path),
                                                        100 * pos // max(total, 1)))
                self.root.update_idletasks()
            try:
                self.frames, self.stats = parse_file(path, self.dialect, prog)
            except Exception as e:  # noqa: BLE001
                self.root.config(cursor="")
                messagebox.showerror(APP_NAME, "Failed to read file:\n%s" % e)
                return
            self.root.config(cursor="")
            self.path = path
            self.root.title("%s - %s" % (APP_NAME, os.path.basename(path)))
            self.t0 = self.frames[0].timestamp if self.frames else 0

            self.types_tree.delete(*self.types_tree.get_children())
            c = Counter((f.name, f.msgid) for f in self.frames)
            for (name, mid), n in sorted(c.items()):
                self.types_tree.insert("", "end", iid=name, text=name, values=(mid, n))
            self.apply_filter()

        def clear_filter(self):
            self.search.set("")
            self.sysid.set("")
            self.compid.set("")
            self.bad_only.set(False)
            self.types_tree.selection_set(())
            self.apply_filter()

        def apply_filter(self):
            sel = set(self.types_tree.selection())
            text = self.search.get().strip().lower()
            try:
                sysid = int(self.sysid.get()) if self.sysid.get().strip() else None
                compid = int(self.compid.get()) if self.compid.get().strip() else None
            except ValueError:
                messagebox.showwarning(APP_NAME, "SysID / CompID must be numbers")
                return
            bad = self.bad_only.get()
            d = self.dialect
            vis = []
            for fr in self.frames:
                if sel and fr.name not in sel:
                    continue
                if sysid is not None and fr.sysid != sysid:
                    continue
                if compid is not None and fr.compid != compid:
                    continue
                if bad and fr.crc_status == CRC_OK:
                    continue
                if text and text not in fr.name.lower() and \
                        text not in fr.summary(d, 100000).lower():
                    continue
                vis.append(fr)
            self.visible = vis
            self._fill_table()

        def _fill_table(self):
            if self._insert_job:
                self.root.after_cancel(self._insert_job)
                self._insert_job = None
            self.msg_tree.delete(*self.msg_tree.get_children())
            rows = self.visible[:MAX_ROWS]
            d = self.dialect
            t0 = self.t0

            def batch(start):
                end = min(start + 3000, len(rows))
                ins = self.msg_tree.insert
                for fr in rows[start:end]:
                    tag = () if fr.crc_status == CRC_OK else (
                        ("bad",) if fr.crc_status == "BAD" else ("unknown",))
                    ins("", "end", iid=str(fr.index), tags=tag, values=(
                        fr.index, fmt_time(fr.timestamp),
                        "%.3f" % ((fr.timestamp - t0) / 1e6) if fr.timestamp else "",
                        fr.version, "%d/%d" % (fr.sysid, fr.compid), fr.seq,
                        fr.name, fr.msgid, fr.length, fr.crc_status,
                        fr.summary(d)))
                if end < len(rows):
                    self.status.set("Showing %d / %d ..." % (end, len(rows)))
                    self._insert_job = self.root.after(1, batch, end)
                else:
                    self._insert_job = None
                    self._update_status()
            batch(0)

        def _update_status(self):
            extra = ""
            if len(self.visible) > MAX_ROWS:
                extra = "  (first %d shown - narrow the filter)" % MAX_ROWS
            self.status.set("%s   |   %d of %d messages shown%s   |   %s" % (
                os.path.basename(self.path or ""), min(len(self.visible), MAX_ROWS),
                len(self.frames), extra, self.stats or ""))

        def on_select(self, _e=None):
            sel = self.msg_tree.selection()
            if not sel:
                return
            fr = self.frames[int(sel[0])]
            d = self.dialect
            ft = self.field_tree
            ft.delete(*ft.get_children())
            if fr.msgdef:
                ft.insert("", "end", text=fr.name, open=True, values=(
                    "msgid %d" % fr.msgid, "", "", "defined in " + fr.msgdef.source, fr.msgdef.description))
            for name, val, units, typ, meaning, desc in field_rows(fr, d):
                ft.insert("", "end", text="    " + name,
                          values=(val, units, typ, meaning, desc))
            self.raw_text.delete("1.0", "end")
            self.raw_text.insert("1.0", "Record #%d at file offset 0x%X, time %s\n\n%s" % (
                fr.index, fr.offset - 8, fmt_time(fr.timestamp), frame_breakdown(fr)))

        def export_csv(self):
            if not self.visible:
                return
            p = filedialog.asksaveasfilename(defaultextension=".csv",
                                             filetypes=[("CSV", "*.csv")])
            if not p:
                return
            d = self.dialect
            with open(p, "w", newline="", encoding="utf-8") as fh:
                w = csv.writer(fh)
                w.writerow(["index", "time", "timestamp_us", "version", "sysid",
                            "compid", "seq", "msgid", "name", "crc", "fields"])
                for fr in self.visible:
                    w.writerow([fr.index, fmt_time(fr.timestamp), fr.timestamp,
                                fr.version, fr.sysid, fr.compid, fr.seq, fr.msgid,
                                fr.name, fr.crc_status,
                                "; ".join("%s=%s" % (f.name, format_value(v))
                                          for f, v in fr.decode(d))])
            self.status.set("Exported %d messages to %s" % (len(self.visible), p))

    root = tk.Tk()
    try:
        ttk.Style().theme_use("vista" if sys.platform == "win32" else "clam")
    except tk.TclError:
        pass
    app = App(root)
    if path:
        root.after(50, app.load, path)
    root.mainloop()
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=APP_NAME)
    ap.add_argument("file", nargs="?", help=".tlog file to open")
    ap.add_argument("--cli", action="store_true", help="print messages to stdout instead of opening the GUI")
    ap.add_argument("--full", action="store_true", help="(--cli) print every field on its own line")
    ap.add_argument("--stats", action="store_true", help="print a per-message count summary")
    ap.add_argument("--csv", metavar="OUT", help="export decoded messages to CSV")
    ap.add_argument("--type", help="comma separated message names to include (CLI/CSV)")
    ap.add_argument("--dialect", default="ardupilotmega",
                    help="dialect name (%s) or path to an XML file" % ", ".join(available_dialects()))
    ap.add_argument("--version", action="version", version="%s %s" % (APP_NAME, VERSION))
    args = ap.parse_args(argv)
    if args.cli or args.stats or args.csv:
        if not args.file:
            ap.error("a .tlog file is required")
        return run_cli(args)
    return run_gui(args.file, args.dialect)


if __name__ == "__main__":
    sys.exit(main())
