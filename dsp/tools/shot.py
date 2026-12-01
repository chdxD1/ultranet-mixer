#!/usr/bin/env python3
"""Take a desktop screenshot through the xdg-desktop-portal (works on GNOME Wayland
from a plain shell). Writes a PNG to the given path.

    shot.py out.png

GNOME asks once whether to allow screenshots for this caller; tick "remember".
"""
import os
import shutil
import sys
import urllib.parse

import gi

gi.require_version("Gio", "2.0")
from gi.repository import Gio, GLib  # noqa: E402

out = sys.argv[1] if len(sys.argv) > 1 else "shot.png"
os.environ.setdefault("DBUS_SESSION_BUS_ADDRESS", "unix:path=/run/user/1000/bus")

bus = Gio.bus_get_sync(Gio.BusType.SESSION, None)
sender = bus.get_unique_name()[1:].replace(".", "_")
token = f"shot{os.getpid()}"
handle = f"/org/freedesktop/portal/desktop/request/{sender}/{token}"
loop = GLib.MainLoop()
result = {}


def on_response(conn, sender_name, path, iface, signal, params):
    code, res = params.unpack()
    result["code"] = code
    result["uri"] = res.get("uri")
    loop.quit()


# subscribe without a path filter: the portal may pick its own handle path
bus.signal_subscribe(None, "org.freedesktop.portal.Request",
                     "Response", None, None, Gio.DBusSignalFlags.NONE, on_response)

opts = {"handle_token": GLib.Variant("s", token),
        "interactive": GLib.Variant("b", False),
        "modal": GLib.Variant("b", True)}
ret = bus.call_sync("org.freedesktop.portal.Desktop", "/org/freedesktop/portal/desktop",
              "org.freedesktop.portal.Screenshot", "Screenshot",
              GLib.Variant("(sa{sv})", ("", opts)), GLib.VariantType("(o)"),
              Gio.DBusCallFlags.NONE, 60000, None)
print("request:", ret.unpack()[0], "(expected", handle + ")", file=sys.stderr)
GLib.timeout_add_seconds(int(os.environ.get("SHOT_TIMEOUT", "180")), loop.quit)
loop.run()

if result.get("code") != 0 or not result.get("uri"):
    sys.exit(f"screenshot refused or timed out: {result}")
src = urllib.parse.unquote(urllib.parse.urlparse(result["uri"]).path)
shutil.move(src, out)
print(out)
