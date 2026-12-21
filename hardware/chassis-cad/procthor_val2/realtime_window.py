"""GTK 3 viewer for the latest complete frame. Run with the system Python."""

import json
import sys
import time
from pathlib import Path

import gi

gi.require_version("Gtk", "3.0")
gi.require_version("Gdk", "3.0")
from gi.repository import Gdk, GdkPixbuf, GLib, Gtk

out = Path(sys.argv[1])
control = out / "camera.json"
camera = (
    json.loads(control.read_text())
    if control.exists()
    else {"azimuth": -85.0, "elevation": -38.0, "distance": 1.5, "paused": False}
)
window = Gtk.Window(title="MuJoCo | ProcTHOR val_2 | LightNav-0.5 | 实时模式")
window.set_position(Gtk.WindowPosition.CENTER)
box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=4)
window.add(box)
events = Gtk.EventBox()
events.set_size_request(1200, 682)
image = Gtk.Image()
events.add(image)
box.pack_start(events, True, True, 0)
label = Gtk.Label(label="正在加载仿真场景和 LightNav 模型…")
box.pack_end(label, False, False, 5)
last = 0
previous = None
frames = (out / "display-gtk.csv").open("w", buffering=1)


def update():
    tmp = out / "camera.tmp"
    tmp.write_text(json.dumps(camera))
    tmp.replace(control)


def drag(_, event):
    global previous
    if event.type == Gdk.EventType.BUTTON_PRESS:
        previous = event.x, event.y
    elif previous is not None:
        camera["azimuth"] -= (event.x - previous[0]) * 0.45
        camera["elevation"] = max(-85, min(5, camera["elevation"] - (event.y - previous[1]) * 0.35))
        previous = event.x, event.y
        update()


def zoom(_, event):
    camera["distance"] = max(
        0.8,
        min(
            4.0, camera["distance"] * (0.88 if event.direction == Gdk.ScrollDirection.UP else 1.14)
        ),
    )
    update()


def key(_, event):
    if event.keyval == Gdk.KEY_space:
        camera["paused"] = not camera["paused"]
        update()


def close(*_):
    (out / "close").touch()
    Gtk.main_quit()


def tick():
    global last
    p = out / "frame.jpg"
    if p.exists():
        stamp = p.stat().st_mtime_ns
        if stamp != last:
            image.set_from_pixbuf(GdkPixbuf.Pixbuf.new_from_file(str(p)))
            last = stamp
            frames.write(f"{time.monotonic()},{stamp}\n")
        status = "已暂停" if camera["paused"] else "实时仿真"
        if (out / "scene_contacts.json").exists():
            status = "仿真结束"
        label.set_text(
            status
            + "    |    左键拖动旋转视角    |    滚轮缩放    |    空格暂停或继续    |    关闭窗口退出"
        )
    return True


window.connect("destroy", close)
window.connect("key-press-event", key)
events.add_events(
    Gdk.EventMask.BUTTON_PRESS_MASK | Gdk.EventMask.BUTTON1_MOTION_MASK | Gdk.EventMask.SCROLL_MASK
)
events.connect("button-press-event", drag)
events.connect("motion-notify-event", drag)
events.connect("scroll-event", zoom)
update()
window.show_all()
GLib.timeout_add(5, tick)
Gtk.main()
