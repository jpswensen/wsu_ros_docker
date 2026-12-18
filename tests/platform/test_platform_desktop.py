"""MATE desktop sanity (no X server needed): the panel menu and its applets are installed and the
session starts no pop-ups that cover the desktop (Dockerfile steps 3, 6 and 6c, root/ gschema override)."""
import configparser
import glob
import os
import subprocess

import pytest

pytestmark = pytest.mark.unit

AUTOSTART = "/etc/xdg/autostart"
APPLICATIONS = "/usr/share/applications"


def gsettings_default(schema, key):
    """Value of a key as the schema + vendor overrides define it (no per-user dconf database)."""
    env = dict(os.environ, GSETTINGS_BACKEND="memory")
    out = subprocess.run(["gsettings", "get", schema, key], capture_output=True, text=True, env=env, timeout=60)
    assert out.returncode == 0, out.stderr
    return out.stdout.strip()


def test_brisk_menu_applet_is_installed_and_registered():
    # the top-left "Menu" of the panel is the Brisk Menu applet (out-of-process, started by D-Bus activation)
    binaries = glob.glob("/usr/lib/*/brisk-menu/brisk-menu")
    assert binaries and os.access(binaries[0], os.X_OK), "mate-applet-brisk-menu is not installed"
    service = "/usr/share/dbus-1/services/org.mate.panel.applet.BriskMenuFactory.service"
    exec_line = [l for l in open(service) if l.startswith("Exec=")][0].split("=", 1)[1].strip()
    assert os.path.exists(exec_line.split()[0]), f"{service} points at a missing binary: {exec_line}"
    assert "com.solus-project.brisk-menu" in subprocess.run(
        ["gsettings", "list-schemas"], capture_output=True, text=True, timeout=60).stdout


def test_default_panel_layout_has_the_brisk_menu():
    assert gsettings_default("org.mate.panel", "default-layout") == "'familiar'"
    layout = open("/usr/share/mate-panel/layouts/familiar.layout").read()
    assert "BriskMenuFactory::BriskMenu" in layout, "the default panel layout has no menu applet"


def test_brisk_menu_favourites_are_installed_programs():
    favourites = gsettings_default("com.solus-project.brisk-menu", "favourites")
    ids = [x.strip("' ") for x in favourites.strip("[]").split(",") if x.strip("' ")]
    assert ids, "the Brisk Menu opens on an empty Favourites page"
    missing = [i for i in ids if not os.path.exists(os.path.join(APPLICATIONS, i))]
    assert not missing, f"favourites without a .desktop file: {missing}"
    hidden = [i for i in ids if "NoDisplay=true" in open(os.path.join(APPLICATIONS, i), encoding="utf-8").read()]
    assert not hidden, f"favourites the menu would not show (NoDisplay=true): {hidden}"


@pytest.mark.parametrize("name", ["update-notifier", "ubuntu-advantage-notification"])
def test_update_pop_ups_are_not_autostarted(name):
    # update-notifier's check-new-release-gtk opened an "Ubuntu 26.04.1 LTS Upgrade Available" dialog at login
    cp = configparser.RawConfigParser(strict=False)
    cp.optionxform = str
    cp.read(os.path.join(AUTOSTART, f"{name}.desktop"), encoding="utf-8")
    assert cp.get("Desktop Entry", "Hidden", fallback="false") == "true", f"{name} still starts with the session"


def test_release_upgrade_prompt_is_off():
    cp = configparser.RawConfigParser()
    cp.read("/etc/update-manager/release-upgrades")
    assert cp.get("DEFAULT", "Prompt") == "never"


def test_session_start_script_is_executable_and_hands_over_to_me485():
    script = "/defaults/startwm.sh"
    assert os.access(script, os.X_OK)
    text = open(script).read()
    assert "sudo -u me485 dbus-launch --exit-with-session mate-session" in text


# ---- KasmVNC (Dockerfile step 6d: 1.5.2 overlay on the base's frozen 1.3.3) ----
# The base's 1.3.3 Xvnc segfaulted in rfb::VNCServerST::writeUpdate on early connects
# (~45% of connects within 2 s of start); 1.5.2 did not in 30 trials. Keep these in step
# with KASMVNC_VERSION in the Dockerfile (override with WSU_EXPECT_KASMVNC).
KASMVNC_EXPECTED = os.environ.get("WSU_EXPECT_KASMVNC", "1.5.2")
KASMVNC_WWW = "/usr/local/share/kasmvnc/www"


def test_xvnc_is_the_pinned_kasmvnc_release():
    out = subprocess.run(["/usr/local/bin/Xvnc", "-version"], capture_output=True, text=True, timeout=60)
    text = out.stdout + out.stderr
    assert f"KasmVNC {KASMVNC_EXPECTED}" in text, f"expected KasmVNC {KASMVNC_EXPECTED}, got: {text.splitlines()[:1]}"


def test_xvnc_has_no_missing_shared_libraries():
    out = subprocess.run(["ldd", "/usr/local/bin/Xvnc"], capture_output=True, text=True, timeout=60)
    assert "not found" not in out.stdout, out.stdout


def test_web_client_is_the_new_release_not_the_bases():
    # 1.3.3's client is www/dist/main.bundle.js; the 1.5.x client is a bundle of hashed files under www/assets/
    assert os.path.isfile(os.path.join(KASMVNC_WWW, "index.html"))
    assert not os.path.exists(os.path.join(KASMVNC_WWW, "dist", "main.bundle.js")), "the base's 1.3.3 web client is still there"
    assets = os.path.join(KASMVNC_WWW, "assets")
    assert glob.glob(os.path.join(assets, "*.js")), f"no client bundle in {assets}"
    assert "assets/" in open(os.path.join(KASMVNC_WWW, "index.html"), encoding="utf-8").read()
    # the server finds its client through either path
    assert os.path.realpath("/usr/share/kasmvnc/www") == os.path.realpath(KASMVNC_WWW)


def test_no_leftovers_of_the_replaced_kasmvnc():
    leftovers = glob.glob("/usr/local/bin/Xvnc.*") + glob.glob("/usr/local/share/kasmvnc/www.*") + glob.glob("/tmp/kasmvnc*")
    assert not leftovers, leftovers
