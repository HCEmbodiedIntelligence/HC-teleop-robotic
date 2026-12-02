"""Desktop entry point. The browser owns the operator account and robot session."""

import argparse
import ctypes
from ctypes import wintypes
import threading
import tkinter as tk
from tkinter import messagebox, ttk
import webbrowser

from windows_client.lan import LanRelay, read_lan_config
from windows_client.platform_video import PlatformVideo
from windows_client.preferences import connection_defaults, save_connection
from windows_client.bridge import BrowserBridge, Receiver, site_origin

TITLE = "HC 遥操作 · 设备连接"


def choose_connection(root, config, defaults):
    dialog = tk.Toplevel(root)
    dialog.title("HC 遥操作 · 连接方式")
    frame = ttk.Frame(dialog, padding=20)
    frame.pack(fill="both", expand=True)
    last_mode, last_headset, last_site = defaults
    mode = tk.StringVar(value=last_mode)
    headset = tk.StringVar(value=last_headset)
    address = tk.StringVar(value=last_site)
    ttk.Radiobutton(frame, text="局域网直连", value="lan", variable=mode,
                    state="normal" if config else "disabled").grid(row=0, column=0, sticky="w")
    ttk.Radiobutton(frame, text="正式数据平台", value="platform", variable=mode).grid(row=0, column=1, sticky="w")
    ttk.Label(frame, text="平台模式 · PICO 的局域网 IP").grid(row=1, column=0, columnspan=2, sticky="w", pady=(14, 2))
    ttk.Entry(frame, textvariable=headset, width=60).grid(row=2, column=0, columnspan=2, sticky="ew")
    ttk.Label(frame, text="遥操作登录页").grid(row=3, column=0, columnspan=2, sticky="w", pady=(10, 2))
    ttk.Entry(frame, textvariable=address, width=60).grid(row=4, column=0, columnspan=2, sticky="ew")
    result = []

    def connect():
        result.append((mode.get(), headset.get().strip(), address.get().strip()))
        dialog.destroy()

    ttk.Button(frame, text="连接", command=connect).grid(row=5, column=1, sticky="e", pady=(14, 0))
    dialog.protocol("WM_DELETE_WINDOW", dialog.destroy)
    root.wait_window(dialog)
    return result[0] if result else None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--site", help="explicit platform operator site")
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--mode", choices=("lan", "platform"), help="select the workstation transport")
    parser.add_argument("--headset", help="PICO IPv4 address on the workstation LAN")
    parser.add_argument("--bind-ip", help="local PICO-facing IPv4 address (defaults to the routed interface)")
    args = parser.parse_args()
    root = tk.Tk()
    root.withdraw()
    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel.CreateMutexW.argtypes = [ctypes.c_void_p, wintypes.BOOL, wintypes.LPCWSTR]
    kernel.CreateMutexW.restype = wintypes.HANDLE
    mutex = kernel.CreateMutexW(None, False, "Local\\HC.Teleop.Workstation.v1")
    if ctypes.get_last_error() == 183:
        user = ctypes.windll.user32
        user.FindWindowW.restype = wintypes.HWND
        user.FindWindowW.argtypes = [wintypes.LPCWSTR, wintypes.LPCWSTR]
        hwnd = user.FindWindowW(None, TITLE)
        if hwnd:
            user.ShowWindow(wintypes.HWND(hwnd), 9)
            user.SetForegroundWindow(wintypes.HWND(hwnd))
        root.destroy()
        return
    lan = video = bridge = None
    try:
        mode = args.mode
        config = read_lan_config() if mode == "lan" or not args.site or mode == "platform" and not args.headset else None
        defaults = connection_defaults(config)
        site = args.site or defaults[2]
        headset = args.headset or defaults[1]
        if mode is None and args.site is None:
            selection = choose_connection(root, config, defaults)
            if not selection:
                root.destroy()
                return
            mode, headset, site = selection
        if mode == "lan":
            if not config:
                raise ValueError("局域网直连需要工位原有的 lan.json 配置")
            lan = LanRelay(config)
        elif mode == "platform":
            if not headset:
                raise ValueError("请填写 PICO 的局域网 IPv4 地址")
            video = PlatformVideo(headset, args.bind_ip)
        receiver = Receiver(lan=lan, platform_video=video)
        site_origin(site)
        bridge = BrowserBridge(receiver, site)
        if lan or video:
            (lan or video).start(receiver)
    except (OSError, ValueError) as exc:
        if lan or video:
            (lan or video).close()
        if bridge:
            bridge.server_close()
        messagebox.showerror("HC 遥操作启动失败", str(exc))
        root.destroy()
        return
    receiver.start()
    threading.Thread(target=bridge.serve_forever, daemon=True).start()
    preference_warning = ""
    if lan or video:
        try:
            save_connection(mode, (lan or video).headset, site)
        except OSError:
            preference_warning = "本次连接已启动，但未能保存连接偏好。"
    root.title(TITLE)
    root.minsize(505, 362)
    root.configure(bg="#f4f6fa")
    outer = ttk.Frame(root, padding=(26, 20))
    outer.pack(fill="both", expand=True)
    ttk.Label(outer, text="设备连接", font=("Microsoft YaHei UI", 18, "bold")).grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 14))
    outer.columnconfigure(1, weight=1)
    values = {}
    for row, label in enumerate(("PICO 数据源", "头显跟踪", "左手柄", "右手柄", "机器人连接" if lan else "网页连接"), 1):
        ttk.Label(outer, text=label).grid(row=row, column=0, sticky="w", padx=(0, 20), pady=5)
        values[label] = ttk.Label(outer, text="等待检测", wraplength=340)
        values[label].grid(row=row, column=1, sticky="w")
    note = tk.StringVar(value="请在 PICO 中打开遥操作应用，头显与电脑连接同一局域网。")
    ttk.Label(outer, textvariable=note, wraplength=460).grid(row=6, column=0, columnspan=2, sticky="w", pady=(14, 8))
    buttons = ttk.Frame(outer)
    buttons.grid(row=7, column=0, columnspan=2, sticky="w")

    def open_page():
        ticket = bridge.issue()
        if not webbrowser.open(site + "#hc-workstation=" + ticket):
            note.set("浏览器未打开。请打开平台遥操作页，点击「复制配对码」并粘贴。")

    def copy_code():
        root.clipboard_clear()
        root.clipboard_append(bridge.issue())
        note.set("配对码已复制，3 分钟内在遥操作网页的「连接本机」中粘贴。")

    if not lan:
        if video:
            note.set(f"在 PICO 选择本工位 {video.local_ip}，在网页登录后选择异地机器人。")
        ttk.Button(buttons, text="打开遥操作网页", command=open_page).pack(side="left", padx=(0, 8))
        ttk.Button(buttons, text="复制配对码", command=copy_code).pack(side="left")
    else:
        note.set(f"在 PICO 选择本工位 {lan.local_ip}。视频和手柄连接到机器人 {lan.robot}。")

    if preference_warning:
        note.set(note.get() + " " + preference_warning)

    def update():
        view = receiver.snapshot()
        frame = view["frame"]
        values["PICO 数据源"]["text"] = view["error"] or view["peer"] or "等待 PICO 输入"
        values["头显跟踪"]["text"] = "已跟踪" if frame and frame["tracking"]["head"] else "等待有效位姿"
        for hand, label in (("left", "左手柄"), ("right", "右手柄")):
            value = "等待有效位姿"
            if frame and frame["tracking"][hand]:
                trigger = frame["inputs"][hand]["trigger"]
                value = f"已跟踪    扳机 {trigger:.2f}" if frame["protocol_version"] == 2 else "已跟踪    v1 仅位姿"
            values[label]["text"] = value
        if lan:
            values["机器人连接"]["text"] = lan.summary()
        else:
            values["网页连接"]["text"] = "已连接" if bridge.active_stream else "等待网页连接"
        root.after(150, update)

    root.deiconify()
    update()
    if not args.no_browser and not lan:
        root.after(400, open_page)
    try:
        root.mainloop()
    finally:
        bridge.stop()
        receiver.close()
        if lan or video:
            (lan or video).close()
        kernel.CloseHandle(wintypes.HANDLE(mutex))


if __name__ == "__main__":
    main()
