# SonoControl on Linux (Debian / Ubuntu)

This folder contains everything needed to build, package, and install the
SonoControl GUI + CLI on a Debian-based Linux desktop. It is **self-contained
and additive** — the Windows build is untouched. All of the Linux work lives on
the `linux-debian` git branch, so reverting to the Windows-only version is just:

```bash
git checkout master
```

The C++ core, CLI, and Qt GUI are all cross-platform already (POSIX serial via
`termios`, BSD sockets, `/dev/tty*` port scanning). This directory adds the
Debian dependency setup, a desktop launcher + icon, and a `.deb` packaging
pipeline driven by CPack.

---

## Quick start

```bash
# 1. Install build + runtime dependencies (Qt 6, CMake, Ninja, compiler)
packaging/linux/install-deps-debian.sh

# 2. Build an installable .deb
packaging/linux/build-deb.sh

# 3. Install it (resolves Qt runtime deps automatically)
sudo apt install ./build-deb/sonocontrol_*.deb
```

After install, **SonoControl** appears in the application menu (Science /
Engineering), or run `sonocontrol_gui` from a terminal. The CLI is `sonocontrol`.

---

## Serial-port permissions

USB serial adapters (FTDI / CH340 / Prolific) appear as `/dev/ttyUSB*` or
`/dev/ttyACM*` and belong to the `dialout` group on Debian. To open them
without root, add your user to that group once, then log out and back in:

```bash
sudo usermod -aG dialout $USER
```

The package's post-install script prints this same reminder.

---

## Building without packaging (plain build)

If you just want to run the app from the build tree:

```bash
cmake -S . -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build-release
./build-release/bin/sonocontrol_gui
```

This is what `scripts/build_release_gui.sh` already does. To skip Qt and build
only the CLI, add `-DSONOCONTROL_BUILD_GUI=OFF`.

---

## What the package installs

| Path | Contents |
|------|----------|
| `/usr/bin/sonocontrol_gui` | Qt Widgets GUI |
| `/usr/bin/sonocontrol` | CLI binary |
| `/usr/share/applications/sonocontrol.desktop` | App-menu launcher |
| `/usr/share/icons/hicolor/scalable/apps/sonocontrol.svg` | App icon |

Runtime dependencies (the exact `libqt6widgets6` / `libqt6network6` / `libc6`
versions) are resolved automatically at package time via
`dpkg-shlibdeps` — no manual dependency list to maintain.

---

## Qt 5 fallback

CMake auto-detects Qt 6 first and falls back to Qt 5. On distributions without
`qt6-base-dev`, install `qtbase5-dev` instead and rebuild; everything else is
identical.

---

## Files in this folder

| File | Purpose |
|------|---------|
| `install-deps-debian.sh` | Install build + runtime dependencies via apt |
| `build-deb.sh` | Configure, build, and run `cpack -G DEB` |
| `sonocontrol.desktop` | Freedesktop launcher entry |
| `sonocontrol.svg` | Scalable application icon |
| `debian/postinst` | Refresh desktop/icon caches; print dialout hint |
| `debian/postrm` | Refresh desktop/icon caches on removal |

The CPack/`.deb` configuration itself lives in the top-level `CMakeLists.txt`,
inside an `if (UNIX AND NOT APPLE)` block at the end of the file.
