"""Windows first-run assistant. Only the optional camera check calls the live MCP."""

import hashlib
import json
import os
from pathlib import Path
from queue import Empty, Queue
import subprocess
import sys
from threading import Thread

ROOT = Path(__file__).resolve().parent
LOCAL = ROOT / ".local"
ENV = LOCAL / "venv"
PYTHON = ENV / "Scripts/python.exe"
STAMP = LOCAL / "installed.txt"
CONFIG = LOCAL / "pilot.json"
RUNNER = LOCAL / "runner.json"


def installations():
    candidates = [os.environ.get("XPLANE_PATH", "")]
    folder = os.environ.get("LOCALAPPDATA")
    if folder:
        try:
            candidates.extend((Path(folder) / "x-plane_install_12.txt").read_text("utf-8-sig").splitlines())
        except (OSError, UnicodeError):
            pass
    found = []
    for raw in candidates:
        path = Path(raw.strip().strip('"'))
        if raw.strip() and path.is_absolute() and (path / "X-Plane.exe").is_file():
            if path not in found:
                found.append(path)
    return found


def fingerprint():
    h = hashlib.sha256()
    for p in [ROOT / "pyproject.toml", *sorted((ROOT / "src/xplane_pilot_mcp").glob("*.py"))]:
        h.update(p.name.encode("utf8"))
        h.update(p.read_bytes())
    return h.hexdigest()


def options(folder, airport, runway):
    return ["--xplane", str(folder), "--navigation-airport", airport.strip().upper(),
            "--navigation-runway", runway.strip().upper()]


def settings(folder, airport, runway, *, streaming=False):
    return {"mcpServers": {"xplane-pilot": {
        "command": str(PYTHON),
        "args": ["-I", "-m", "xplane_pilot_mcp", *options(folder, airport, runway),
                 "--shared-flight-data", "--latest-observations" if streaming else "--observe-after-actions"],
        "env": {"AUTOLAND_COCKPIT_URL": ""},
    }}}


def run(args, message, timeout=90):
    result = subprocess.run(args, cwd=ROOT, encoding="utf8", errors="replace", stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, timeout=timeout, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    if result.returncode:
        LOCAL.mkdir(exist_ok=True)
        (LOCAL / "setup.log").write_text(result.stdout, encoding="utf8")
        raise RuntimeError(message + " See .local/setup.log for details.")
    return result.stdout.strip()


def install(status):
    stamp = fingerprint()
    if PYTHON.is_file() and STAMP.is_file() and STAMP.read_text("ascii").strip() == stamp:
        try:
            run([str(PYTHON), "-I", "-c", "import xplane_pilot_mcp.pilot_controls, mcp, PIL, numpy"],
                "The previous installation needs repair.")
            return
        except RuntimeError:
            status("A package is missing. Checking the installation again.")
    LOCAL.mkdir(exist_ok=True)
    if not PYTHON.exists():
        status("Creating a private Python environment…")
        run([sys.executable, "-I", "-m", "venv", str(ENV)], "Could not create the environment. Check folder permissions.")
    status("Installing the server and its Python packages. This can take a few minutes…")
    run([str(PYTHON), "-I", "-m", "pip", "install", "--no-input", "--disable-pip-version-check",
         "--prefer-binary", "."], "Installation failed. Check your internet connection and Python setup.", timeout=900)
    run([str(PYTHON), "-I", "-m", "xplane_pilot_mcp", "--help"], "The server could not start.")
    STAMP.write_text(stamp, encoding="ascii")


def setup(folder, airport, runway, status):
    root = Path(folder.strip().strip('"'))
    if not root.is_absolute() or not (root / "X-Plane.exe").is_file():
        raise ValueError("Choose the folder that contains X-Plane.exe.")
    if not airport.strip() or not runway.strip():
        raise ValueError("Enter an airport and runway, for example KMCI and 01L.")
    install(status)
    status("Looking for the Cessna 172 and your selected runway in the installed scenery…")
    run([str(PYTHON), "-I", "-m", "xplane_pilot_mcp.check", *options(root, airport, runway)],
        "Check that the stock Cessna 172 SP and this runway are installed.")
    config = json.dumps(settings(root, airport, runway), indent=2)
    runner = json.dumps(settings(root, airport, runway, streaming=True), indent=2)
    CONFIG.write_text(config + "\n", encoding="utf8")
    RUNNER.write_text(runner + "\n", encoding="utf8")
    return config


def connection_test(folder, airport, runway, *, runner=False):
    args = ([str(ROOT / "examples/local_runner.py")] if runner else
            [str(ROOT / "examples/observe.py"), *options(folder, airport, runway)])
    return run([str(PYTHON), "-I", *args],
               "Keep X-Plane visible and paused in the C172 cockpit. Run setup on the same Windows "
               "desktop as the simulator and check its Web API.")


def defaults():
    paths = installations()
    try:
        prior = json.loads(CONFIG.read_text("utf8"))["mcpServers"]["xplane-pilot"]["args"]
        saved = prior[prior.index("--xplane")+1]
        if (Path(saved) / "X-Plane.exe").is_file():
            return paths, saved, prior[prior.index("--navigation-airport")+1], prior[prior.index("--navigation-runway")+1]
    except (OSError, ValueError, KeyError, IndexError, TypeError):
        pass
    return paths, str(paths[0]) if len(paths)==1 else "", "KMCI", "01L"


def console():
    print("\nX-Plane Pilot MCP   |   Connect your AI app to X-Plane 12\n")
    paths, folder, airport, runway = defaults()
    if len(paths)>1:
        for number, item in enumerate(paths, 1):
            print(f"  {number}. {item}")
    answer = input(f"X-Plane folder [{folder}]  ").strip()
    folder = str(paths[int(answer)-1]) if answer.isdigit() and 1<=int(answer)<=len(paths) else answer or folder
    airport = input(f"Airport [{airport}]  ").strip() or airport
    runway = input(f"Runway [{runway}]  ").strip() or runway
    setup(folder, airport, runway, print)
    print("\nReady. Choose 1 for an AI app or 2 for your own local runner.")
    print("Paste into the client. If servers already exist, add only the xplane-pilot entry.\nRestart the client after saving.\n")
    while True:
        print("1  Copy AI app settings          2  Copy local runner settings")
        print("3  Test camera while paused      4  Show settings folder")
        print("5  Test runner while paused      Q  Close")
        choice = input("Choose an option [1]  ").strip().lower() or "1"
        if choice == "q":
            return
        if choice in ("1", "2"):
            selected = CONFIG if choice == "1" else RUNNER
            try:
                subprocess.run(["clip.exe"], input=selected.read_text("utf8").encode("utf-16le"), check=True)
            except (OSError, subprocess.CalledProcessError):
                print(f"Clipboard unavailable. Choose 4 and copy the contents of {selected.name}.")
                continue
            print(f"Copied {selected.name}. You can close this window.\n")
        elif choice in ("3", "5"):
            try:
                print(connection_test(folder, airport, runway, runner=choice == "5"))
            except (RuntimeError, subprocess.TimeoutExpired) as exc:
                print(exc)
        elif choice == "4":
            os.startfile(LOCAL)


def graphical(app):
    import tkinter as tk
    from tkinter import filedialog, ttk

    app.title("X-Plane Pilot MCP")
    app.configure(bg="#f3f6f9")
    app.resizable(True, False)
    app.columnconfigure(0, weight=1)
    panel = tk.Frame(app, bg="white", padx=26, pady=22)
    panel.grid(row=0, column=0, sticky="ew", padx=16, pady=16)
    panel.columnconfigure(0, weight=1)
    ink, muted, green = "#102b3f", "#475d6d", "#086456"

    def text(row, value, size=10, color=muted, bold=False, pad=(0, 6)):
        item = tk.Label(panel, text=value, anchor="w", justify="left", wraplength=615,
                        font=("Segoe UI", size, "bold" if bold else "normal"), bg="white", fg=color)
        item.grid(row=row, column=0, columnspan=3, sticky="ew", pady=pad)
        return item

    text(0, "Connect your AI app to X-Plane 12", 17, ink, True)
    text(1, "Your AI app supplies the model and starts the server. Press Set up to prepare both configurations.")
    text(2, "1    Find X-Plane", 12, ink, True, (12, 6))
    paths, initial, field, strip = defaults()
    folder, airport, runway = tk.StringVar(value=initial), tk.StringVar(value=field), tk.StringVar(value=strip)
    picker = ttk.Combobox(panel, width=58, textvariable=folder, values=list(map(str, paths)))
    picker.grid(row=3, column=0, columnspan=2, sticky="ew", ipady=4)

    def browse():
        selected = filedialog.askdirectory(title="Choose the folder containing X-Plane.exe")
        if selected:
            folder.set(selected)

    ttk.Button(panel, text="Browse", command=browse).grid(row=3, column=2, padx=(8, 0), sticky="ew", ipady=3)
    fields = tk.Frame(panel, bg="white")
    fields.grid(row=4, column=0, columnspan=3, sticky="w", pady=10)
    for caption, var in (("Airport", airport), ("Runway", runway)):
        tk.Label(fields, text=caption, font=("Segoe UI",10), bg="white", fg=ink).pack(side="left")
        ttk.Entry(fields, width=8, textvariable=var).pack(side="left", padx=(6,20), ipady=2)
    text(5, "These select the map. Load the aircraft and set your starting position in X-Plane.")
    text(6, "2    Set up the server", 12, ink, True, (12, 4))
    text(7, "First setup downloads Python packages. You can do this with X-Plane closed.")
    buttons = tk.Frame(panel, bg="white")
    buttons.grid(row=8, column=0, columnspan=3, sticky="w", pady=4)
    text(9, "3    Connect your AI app", 12, ink, True, (12, 4))
    text(10, "Copy the settings into your app’s local MCP configuration. If it already contains servers, "
             "add just the xplane-pilot entry. Restart the app and ask it to observe the cockpit.")
    text(11, "For either test, pause X-Plane in the stock Cessna 172 SP cockpit on this desktop. "
             "Each test requests one image and sends no flight commands.", pad=(6, 8))
    actions = tk.Frame(panel, bg="white")
    actions.grid(row=12, column=0, columnspan=3, sticky="w")
    status = text(13, "Ready to check your installation." if folder.get() else "Select the X-Plane folder above.",
                  10, green, True, (15, 0))
    queue = Queue()
    state = {"config": None, "busy": False}

    def btn(parent, title, command, primary=False):
        b = tk.Button(parent, text=title, command=command, padx=14, pady=6, bd=0, cursor="hand2",
                      fg="white" if primary else ink, bg=green if primary else "#e5edf3",
                      font=("Segoe UI", 10, "bold" if primary else "normal"))
        b.pack(side="left", padx=(0, 8))
        return b

    def refresh(*_):
        if _:
            state["config"] = None
            status.config(text="Click Set up to check the new selection.", fg=green)
        install_button.config(state="disabled" if state["busy"] else "normal")
        for button in (copy_button, runner_button, camera_button, test_runner, open_button):
            button.config(state="normal" if state["config"] and not state["busy"] else "disabled")

    def values():
        return folder.get(), airport.get(), runway.get()

    def launch(test=None):
        chosen = values()
        state["busy"] = True
        refresh()
        status.config(text="Checking the simulator camera…" if test else "Checking setup…", fg=green)

        def worker():
            try:
                if test:
                    result = connection_test(*chosen, runner=test == "runner")
                    queue.put(("camera", result.splitlines()[-1], chosen))
                else:
                    result = setup(*chosen, lambda message: queue.put(("progress", message, chosen)))
                    queue.put(("done", result, chosen))
            except Exception as exc:
                queue.put(("error", str(exc), chosen))

        Thread(target=worker, daemon=True).start()

    def poll():
        try:
            kind, message, chosen = queue.get_nowait()
        except Empty:
            pass
        else:
            if kind != "progress":
                state["busy"] = False
            if chosen == values():
                if kind == "done":
                    state["config"] = message
                    message = "Setup complete. Copy the settings or test the cockpit camera."
                status.config(text=message, fg="#a03c20" if kind=="error" else green)
            refresh()
        app.after(100, poll)

    def copy(runner=False):
        app.clipboard_clear()
        app.clipboard_append(RUNNER.read_text("utf8") if runner else state["config"])
        message = ("Copied the streaming configuration for your local runner." if runner else
                   "Copied. Paste into your AI app’s MCP configuration and restart the app.")
        status.config(text=message, fg=green)

    install_button = btn(buttons, "Set up", launch, True)
    copy_button = btn(actions, "Copy AI app settings", copy, True)
    runner_button = btn(actions, "Copy runner settings", lambda: copy(True))
    open_button = btn(actions, "Open folder", lambda: os.startfile(LOCAL))
    camera_button = btn(buttons, "Test camera", lambda: launch("camera"))
    test_runner = btn(buttons, "Test runner", lambda: launch("runner"))
    for var in (folder, airport, runway):
        var.trace_add("write", refresh)
    refresh()
    poll()
    app.mainloop()


def setup_window():
    if "--console" in sys.argv[1:]:
        return None
    try:
        import tkinter
    except ImportError:
        return None
    try:
        return tkinter.Tk()
    except tkinter.TclError:
        return None


if __name__ == "__main__":
    window = setup_window()
    if window is None:
        try:
            console()
        except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
            print(error)
            raise SystemExit(1)
    else:
        graphical(window)
