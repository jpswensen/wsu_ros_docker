# WSU robotics course image: Ubuntu 24.04 MATE desktop (KasmVNC, browser on :3000)
# + ROS 2 Jazzy + Gazebo Harmonic (ros_gz) + TurtleBot3 + Nav2/SLAM + VS Code,
# for linux/amd64 AND linux/arm64 (native on Apple Silicon).
#
# Build:   docker buildx build --platform linux/amd64,linux/arm64 -t <name> .
#          docker compose build           (native architecture only)
#
# REPRODUCIBILITY: every external input is pinned (see the ARGs below and the
# image LABELs):
#   * base image            tag@sha256 of the multi-arch index
#   * Ubuntu packages       snapshot.ubuntu.com/ubuntu/<UBUNTU_SNAPSHOT>
#   * ROS 2 / Gazebo debs   snapshots.ros.org/jazzy/<ROS_SNAPSHOT>
#                           (Gazebo Harmonic comes from ROS' ros-jazzy-gz-*-vendor
#                            packages, so no packages.osrfoundation.org is used)
#   * VS Code               versioned .deb per architecture + sha256
#   * Firefox               versioned Mozilla tarball per architecture + sha256
#   * KasmVNC server        versioned GitHub release .deb per architecture + sha256
#                           (replaces the base's frozen 1.3.3, see step 6d)
#   * PyPI                  docker/requirements-pip.txt (== and --require-hashes)
#   * apt signing keys      vendored in keys/ (no network fetch of keys)
# Bumping a pin is a deliberate edit of the ARG values below.
#
# NOTE ON THE BASE IMAGE: linuxserver.io no longer builds Ubuntu 24.04 desktop
# bases (baseimage-kasmvnc is superseded by baseimage-selkies, whose noble tag
# is deprecated), so this base is frozen (built 2025-07-12). It is pinned by
# digest on purpose; Ubuntu security fixes still arrive through the apt snapshot.
# The base's KasmVNC server (1.3.3, built from a 2024-12 master commit) is NOT used as
# shipped: it segfaults on early connects, so step 6d overlays KasmVNC 1.5.2.

ARG BASE_IMAGE=ghcr.io/linuxserver/baseimage-kasmvnc:ubuntunoble-8076605d-ls70@sha256:c6d902c207d6e4a66ca41ce36dda549cd58a5bc8d353468b24b0cf780eb528c8
FROM ${BASE_IMAGE}

# ---- pins ------------------------------------------------------------------
ARG BASE_IMAGE
ARG UBUNTU_SNAPSHOT=20261201T000000Z
ARG ROS_DISTRO=jazzy
ARG ROS_SNAPSHOT=2026-11-16
ARG VSCODE_VERSION=1.151.0
ARG VSCODE_SHA256_AMD64=052130651145c4e2d1fb95b56af56712cdba64059d3fba89025f3feb8b08cfd4
ARG VSCODE_SHA256_ARM64=60c4a8f639727b73e179e742841f3acb975606746a0f907fedb2c461753af607
ARG FIREFOX_VERSION=162.0.1
ARG FIREFOX_SHA256_AMD64=0bba1f8c3c0187f1a1fff7de07ff4eb25a6524eb8ed2de8d638a2eed1e310d1a
ARG FIREFOX_SHA256_ARM64=4e94ed4330ff46b6acbcd89454c65483f8403bb48cb0513d68a017ec62f3d970
# KASMVNC_VERSION / KASMVNC_SHA256_*: declared at step 6d (every ARG is part of the cache
# key of the RUN steps after it; declaring them there keeps the ROS/desktop layers cached)
# set automatically by BuildKit: amd64 | arm64
ARG TARGETARCH

LABEL org.opencontainers.image.title="wsu-ros" \
      org.opencontainers.image.description="WSU robotics: Ubuntu 24.04 MATE (KasmVNC) + ROS 2 Jazzy + Gazebo Harmonic + TurtleBot3" \
      wsu.base.image="${BASE_IMAGE}" \
      wsu.ubuntu.snapshot="${UBUNTU_SNAPSHOT}" \
      wsu.ros.distro="${ROS_DISTRO}" \
      wsu.ros.snapshot="${ROS_SNAPSHOT}" \
      wsu.vscode.version="${VSCODE_VERSION}" \
      wsu.firefox.version="${FIREFOX_VERSION}"

# title shown in the browser tab (KasmVNC client)
ENV TITLE="Ubuntu MATE"

# ---- vendored files (nothing is fetched from a moving ref) -------------------
#  keys/ros-snapshots-archive-keyring.gpg  signs snapshots.ros.org
#      fingerprint 4B63 CF8F DE49 746E 98FA 01DD AD19 BAB3 CBF1 25EA
#      !! EXPIRES 2027-06-01 !! A rebuild after that date needs a renewed key
#      (the image already built is unaffected).
#  keys/ros-archive-keyring.gpg            signs the live packages.ros.org repo
#      fingerprint C1CF 6E31 E6BA DE88 68B1 72B4 F42E D6FB AB17 C654 (expires 2030-06-01)
COPY keys/ros-snapshots-archive-keyring.gpg keys/ros-archive-keyring.gpg /usr/share/keyrings/
# keep Ubuntu's snap-only "firefox" stub package from ever being installed
COPY root/etc/apt/preferences.d/firefox-no-snap /etc/apt/preferences.d/firefox-no-snap

# ---- 1. apt: switch to the pinned snapshots, bring the base up to date --------
# The base uses a classic one-line /etc/apt/sources.list (archive.ubuntu.com on
# amd64, ports.ubuntu.com on arm64). `apt --snapshot` / APT::Snapshot crash in
# this base's apt, so the URIs are rewritten explicitly; snapshot.ubuntu.com
# serves both architectures under /ubuntu/. The original sources are saved in
# /usr/share/wsu-apt-orig and put back at the very end of the build.
# docker.list (download.docker.com) cannot be snapshotted; it is set aside so
# that `apt-get upgrade` only ever sees pinned repositories.
RUN set -eux; \
    export DEBIAN_FRONTEND=noninteractive; \
    mkdir -p /usr/share/wsu-apt-orig; \
    cp -a /etc/apt/sources.list /usr/share/wsu-apt-orig/sources.list; \
    mv /etc/apt/sources.list.d/docker.list /usr/share/wsu-apt-orig/docker.list; \
    sed -E "s#https?://(archive|security|ports)\.ubuntu\.com/ubuntu(-ports)?/#https://snapshot.ubuntu.com/ubuntu/${UBUNTU_SNAPSHOT}/#" \
        /usr/share/wsu-apt-orig/sources.list | grep -E '^deb ' > /etc/apt/sources.list; \
    printf '%s\n' \
        'Types: deb' \
        "URIs: http://snapshots.ros.org/${ROS_DISTRO}/${ROS_SNAPSHOT}/ubuntu" \
        'Suites: noble' \
        'Components: main' \
        'Signed-By: /usr/share/keyrings/ros-snapshots-archive-keyring.gpg' \
        > /etc/apt/sources.list.d/ros2-snapshot.sources; \
    apt-get update; \
    apt-get upgrade -y; \
    apt-get clean; rm -rf /var/lib/apt/lists/*

# ---- 2. ROS 2 Jazzy, Gazebo Harmonic (ros_gz), TurtleBot3, Nav2, SLAM ---------
# Explicit names, no turtlebot3* glob (that would drag in -dbgsym and the heavy
# application/YOLO/autorace packages). Notes:
#   ros-jazzy-desktop         already contains turtlesim, cv_bridge, image_transport,
#                             rqt_image_view, rviz2, demo_nodes_*, launch_testing_ros
#   ros-jazzy-ros-gz          ros_gz_sim/bridge/image + Gazebo Harmonic vendor packages
#   ros-jazzy-tf-transformations / -gazebo-msgs  imported by course code
RUN set -eux; \
    export DEBIAN_FRONTEND=noninteractive; \
    apt-get update; \
    apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-desktop \
        ros-${ROS_DISTRO}-turtlebot3 \
        ros-${ROS_DISTRO}-turtlebot3-msgs \
        ros-${ROS_DISTRO}-turtlebot3-simulations \
        ros-${ROS_DISTRO}-ros-gz \
        ros-${ROS_DISTRO}-navigation2 \
        ros-${ROS_DISTRO}-nav2-bringup \
        ros-${ROS_DISTRO}-cartographer \
        ros-${ROS_DISTRO}-cartographer-ros \
        ros-${ROS_DISTRO}-slam-toolbox \
        ros-${ROS_DISTRO}-cv-bridge \
        ros-${ROS_DISTRO}-image-transport \
        ros-${ROS_DISTRO}-tf-transformations \
        ros-${ROS_DISTRO}-gazebo-msgs \
        ros-${ROS_DISTRO}-teleop-twist-keyboard \
        python3-colcon-common-extensions \
        python3-argcomplete; \
    apt-get clean; rm -rf /var/lib/apt/lists/*

# ---- 3. desktop, tools, Python stack, headless-rendering support --------------
#   Python (system python3.12, shared by ROS / colcon / pytest / the desktop):
#     numpy scipy sklearn (incl. sklearn.cluster.HDBSCAN) matplotlib (+ python3-tk
#     for the TkAgg backend) opencv pytest transforms3d (apt); the one PyPI-only
#     module, `transform3d`, is added in step 5.
#   Headless rendering (tests, CI, ssh): xvfb + Mesa software GL/EGL.
#   build-essential/cmake/python3-dev: students colcon-build C++ / ament packages.
RUN set -eux; \
    export DEBIAN_FRONTEND=noninteractive; \
    apt-get update; \
    apt-get install -y --no-install-recommends \
        ayatana-indicator-application \
        mate-applets \
        mate-applet-brisk-menu \
        mate-terminal \
        pluma \
        ubuntu-mate-artwork \
        ubuntu-mate-default-settings \
        ubuntu-mate-desktop \
        ubuntu-mate-icon-themes \
        dbus-x11 \
        xdg-utils \
        fonts-dejavu-core \
        gedit nano vim less htop tmux unzip zip xz-utils \
        curl wget ca-certificates gnupg git \
        iputils-ping net-tools \
        openssh-server \
        x11vnc \
        build-essential cmake \
        python3-dev python3-pip python3-venv python3-setuptools python3-wheel \
        python3-numpy python3-scipy python3-sklearn python3-matplotlib python3-tk \
        python3-opencv python3-yaml python3-joblib python3-werkzeug \
        python3-pytest python3-pytest-timeout python3-transforms3d \
        xvfb xauth x11-utils mesa-utils libgl1-mesa-dri libegl1 libegl-mesa0 \
        libasound2t64 libatk1.0-0t64 libcairo-gobject2 libcairo2 libdbus-1-3 \
        libdbus-glib-1-2 libfontconfig1 libfreetype6 libgdk-pixbuf-2.0-0 \
        libglib2.0-0t64 libgtk-3-0t64 libpango-1.0-0 libpangocairo-1.0-0 \
        libx11-6 libx11-xcb1 libxcb-shm0 libxcb1 libxcomposite1 libxcursor1 \
        libxdamage1 libxext6 libxfixes3 libxi6 libxrandr2 libxrender1 libxtst6; \
    apt-get clean; rm -rf /var/lib/apt/lists/*

# ---- 4. VS Code (pinned .deb per architecture, sha256 verified) ---------------
# add-microsoft-repo=false: do not add Microsoft's moving apt repo/key.
RUN set -eux; \
    export DEBIAN_FRONTEND=noninteractive; \
    case "${TARGETARCH}" in \
        amd64) VS_ARCH=x64;   VS_SHA="${VSCODE_SHA256_AMD64}" ;; \
        arm64) VS_ARCH=arm64; VS_SHA="${VSCODE_SHA256_ARM64}" ;; \
        *) echo "unsupported TARGETARCH '${TARGETARCH}'" >&2; exit 1 ;; \
    esac; \
    curl -fsSL -o /tmp/code.deb "https://update.code.visualstudio.com/${VSCODE_VERSION}/linux-deb-${VS_ARCH}/stable"; \
    echo "${VS_SHA}  /tmp/code.deb" | sha256sum -c -; \
    echo "code code/add-microsoft-repo boolean false" | debconf-set-selections; \
    apt-get update; \
    apt-get install -y --no-install-recommends /tmp/code.deb; \
    apt-get clean; rm -rf /var/lib/apt/lists/* /tmp/code.deb

# ---- 4b. Firefox (official versioned tarball, sha256 verified) ----------------
# Ubuntu's firefox is a snap stub, Mozilla's apt repo only keeps the last 5
# releases and the PPA cannot be snapshotted; archive.mozilla.org tarballs are
# immutable. In-app updates are disabled by /opt/firefox/distribution/policies.json.
RUN set -eux; \
    case "${TARGETARCH}" in \
        amd64) FF_ARCH=x86_64;  FF_SHA="${FIREFOX_SHA256_AMD64}" ;; \
        arm64) FF_ARCH=aarch64; FF_SHA="${FIREFOX_SHA256_ARM64}" ;; \
        *) echo "unsupported TARGETARCH '${TARGETARCH}'" >&2; exit 1 ;; \
    esac; \
    curl -fsSL -o /tmp/firefox.tar.xz "https://archive.mozilla.org/pub/firefox/releases/${FIREFOX_VERSION}/linux-${FF_ARCH}/en-US/firefox-${FIREFOX_VERSION}.tar.xz"; \
    echo "${FF_SHA}  /tmp/firefox.tar.xz" | sha256sum -c -; \
    tar -C /opt -xJf /tmp/firefox.tar.xz; \
    ln -s /opt/firefox/firefox /usr/local/bin/firefox; \
    update-alternatives --install /usr/bin/x-www-browser x-www-browser /opt/firefox/firefox 200; \
    update-alternatives --install /usr/bin/gnome-www-browser gnome-www-browser /opt/firefox/firefox 200; \
    rm -f /tmp/firefox.tar.xz

# ---- 5. PyPI-only Python modules (hash-pinned, see docker/requirements-pip.txt)
COPY docker/requirements-pip.txt /tmp/requirements-pip.txt
RUN set -eux; \
    pip3 install --break-system-packages --no-cache-dir --no-deps \
        --require-hashes -r /tmp/requirements-pip.txt; \
    python3 -c "from transform3d import Transform; print('transform3d import OK')"; \
    rm -f /tmp/requirements-pip.txt

# ---- 6. users, ssh, desktop defaults ------------------------------------------
# Who runs what (verified): the base starts the desktop as 'abc' (HOME=/config,
# PUID from compose) but /defaults/startwm.sh (root/defaults/startwm.sh) hands
# the whole MATE session over to 'me485' (sudo -H -u me485), so desktop
# terminals AND ssh logins are both 'me485' with HOME=/home/me485.
# The shared ROS environment lives in /etc/profile.d/wsu-ros.sh (COPY below) and
# is sourced for login shells (ssh), for every interactive bash
# (/etc/bash.bashrc: desktop terminals, also user 'abc') and from ~me485/.bashrc
# before the interactive guard (non-interactive `ssh host cmd`).
RUN set -eux; \
    useradd -m -s /bin/bash me485; \
    usermod -aG sudo me485; \
    echo "me485:me485" | chpasswd; \
    ln -s /config /home/me485/config; \
    mkdir -p /run/sshd; \
    sed -i 's/^#\?PasswordAuthentication.*/PasswordAuthentication yes/' /etc/ssh/sshd_config; \
    sed -i 's/^#\?PermitRootLogin.*/PermitRootLogin no/' /etc/ssh/sshd_config; \
    sed -i 's/^#\?UsePAM.*/UsePAM yes/' /etc/ssh/sshd_config; \
    rm -f /etc/xdg/autostart/mate-power-manager.desktop /etc/xdg/autostart/mate-screensaver.desktop; \
    mkdir -p /etc/s6-overlay/s6-rc.d/svc-sshd /etc/s6-overlay/s6-rc.d/user/contents.d; \
    echo 'longrun' > /etc/s6-overlay/s6-rc.d/svc-sshd/type; \
    printf '%s\n' '#!/bin/sh' 'mkdir -p /run/sshd' 'exec /usr/sbin/sshd -D' > /etc/s6-overlay/s6-rc.d/svc-sshd/run; \
    chmod +x /etc/s6-overlay/s6-rc.d/svc-sshd/run; \
    touch /etc/s6-overlay/s6-rc.d/user/contents.d/svc-sshd; \
    mkdir -p /tmp/.X11-unix; chown root:root /tmp/.X11-unix; chmod 1777 /tmp/.X11-unix

# files from the repo: startwm.sh (x11vnc + MATE as me485), profile.d ROS env,
# firefox .desktop + policies, gschema theme override, kclient logo
COPY root/ /

# MATE theme / terminal zoom keys as a gschema override. The old `gsettings set`
# build steps ran without a D-Bus session and wrote to the wrong HOME, so they
# never reached the me485 session; an override is read by every session.
# Yaru-MATE-dark ships in ubuntu-mate-artwork on noble (checked at build time).
RUN set -eux; \
    test -d /usr/share/themes/Yaru-MATE-dark; \
    glib-compile-schemas /usr/share/glib-2.0/schemas; \
    echo '[ -r /etc/profile.d/wsu-ros.sh ] && . /etc/profile.d/wsu-ros.sh' >> /etc/bash.bashrc; \
    { echo '[ -r /etc/profile.d/wsu-ros.sh ] && . /etc/profile.d/wsu-ros.sh'; cat /home/me485/.bashrc; } > /tmp/me485.bashrc; \
    install -o me485 -g me485 -m 644 /tmp/me485.bashrc /home/me485/.bashrc; rm -f /tmp/me485.bashrc; \
    chmod +x /defaults/startwm.sh

# ---- 6b. cheaper TurtleBot3 simulation for software rendering ----------------
# Without a GPU the stock TurtleBot3 sim is slow: gz sim 8 renders every sensor on one render
# thread and the physics waits for it, so the RTF pays the whole render cost (llvmpipe: ~90 ms
# per 640x480 camera frame, ~145 ms per 360 degree gpu_lidar scan). docker/patch-tb3-sim.sh
# edits the INSTALLED ros-jazzy-turtlebot3-gazebo files: waffle camera -> 640x480 @ 15 Hz (what
# the real Waffle has; same topics/frames/FOV), physics step 1 ms -> 4 ms (real_time_update_rate
# 1000 -> 250) in all stock TB3 worlds, waffle/waffle_pi lidar 10 -> 5 Hz (the burger's and the
# Humble/Classic rate), and "camera on demand": the spawn launch file no longer starts
# ros_gz_image's image_bridge (it kept the camera rendering at all times) and the bridge YAML
# of waffle/waffle_pi/burger_cam bridges camera/image_raw and camera/camera_info with
# `lazy: true`, so the camera renders only while a ROS node subscribes (the image_transport
# sub-topics such as /camera/image_raw/compressed disappear). The 5 Hz scan also needs the
# Nav2 collision monitor's scan source_timeout raised 0.2 -> 0.5 s in the waffle/waffle_pi
# turtlebot3_navigation2 parameter files (the stock 0.2 s stopped the robot ~22 % of the time).
# Measured numbers are in the comments of the script and in README "Performance notes". It
# fails the build if the stock values are not found. NOTE: these files are owned
# by the Debian package, so a student's `sudo apt upgrade` that updates
# ros-jazzy-turtlebot3-gazebo would silently revert the patch (re-run
# `sudo /usr/local/bin/wsu-patch-tb3-sim` to re-apply it). Placed after the ROS layers
# and before the Fuel pre-warm so the heavy layers stay cached.
COPY docker/patch-tb3-sim.sh /usr/local/bin/wsu-patch-tb3-sim
RUN chmod +x /usr/local/bin/wsu-patch-tb3-sim && /usr/local/bin/wsu-patch-tb3-sim

# ---- 6c. no "Ubuntu upgrade available" pop-ups ---------------------------------
# ubuntu-mate-desktop pulls in update-notifier, whose autostart runs
# check-new-release-gtk at every login: on this 24.04 image it opens a dialog in the
# middle of the desktop ("Ubuntu 26.04.1 LTS Upgrade Available ... Yes, Upgrade Now";
# declining opens a second modal dialog) and would let a student upgrade the
# distribution under the pinned ROS/Gazebo stack. The image is upgraded by rebuilding
# it with newer pins, never in place, so: never prompt, and do not autostart the
# notifier (and the Ubuntu Pro notifier, which talks to the same service).
RUN set -eux; \
    sed -i 's/^Prompt=.*/Prompt=never/' /etc/update-manager/release-upgrades; \
    grep -qx 'Prompt=never' /etc/update-manager/release-upgrades; \
    for f in update-notifier ubuntu-advantage-notification; do \
        test -f "/etc/xdg/autostart/$f.desktop"; \
        sed -i '/^Hidden=/d; /^\[Desktop Entry\]/a Hidden=true' "/etc/xdg/autostart/$f.desktop"; \
        grep -qx 'Hidden=true' "/etc/xdg/autostart/$f.desktop"; \
    done

# ---- 6d. KasmVNC 1.5.2 instead of the base's 1.3.3 -----------------------------
# The base image ships KasmVNC 1.3.3 (a 2024-12 master build, frozen with the base).
# Its Xvnc crashes with a segmentation fault in rfb::VNCServerST::writeUpdate shortly
# after a browser connects to a freshly started desktop: measured with 70 trials,
# ~45% of the connects made within 2 s of the web server coming up (9 of 20; about 17%
# at 12 s), with real Chrome and headless Chromium, DPR 1 and 2. A crash kills the X
# server and with it the whole MATE session (open work is lost). The same protocol on
# KasmVNC 1.5.2 gave 0 crashes in 30 connects (24 headless, 6 real Chrome), a 20-minute
# Gazebo soak and an arm64 (QEMU) boot, and the 1.5.2 web client also fixes the
# "KasmVNC encountered an error ... lastActiveAt" overlay of first visits.
# Only the two pieces the base's s6 service uses are replaced: the Xvnc binary
# (/usr/local/bin/Xvnc, shipped as `Xkasmvnc` in the .deb) and its web client
# (/usr/local/share/kasmvnc/www, /usr/share/kasmvnc/www links to it). The .deb is not
# installed (its dependencies are already present; ldd is checked below), the s6 run
# script and its command line stay exactly as in the base.
# To bump: pick a release at https://github.com/kasmtech/KasmVNC/releases, set
# KASMVNC_VERSION and both sha256 values (the .deb name is
# kasmvncserver_ubuntu_noble_<version>_<amd64|arm64>.deb for 1.5.1+; 1.5.0 and older
# omit "ubuntu_"). The build fails if `Xvnc -version` does not report that version.
# pins for this step: KasmVNC release (https://github.com/kasmtech/KasmVNC/releases): noble .deb per arch
ARG KASMVNC_VERSION=1.5.2
ARG KASMVNC_SHA256_AMD64=89a5d1fbe9e032b122202be158a2b25f15c97e0a5b8dcf92a5e6835c7b7b2acd
ARG KASMVNC_SHA256_ARM64=4d680f3d1eb77fb155ae67af7f9fa25d7fbd38a7f69ae146784c7f738e2eed1a
RUN set -eux; \
    case "${TARGETARCH}" in \
        amd64) K_SHA="${KASMVNC_SHA256_AMD64}" ;; \
        arm64) K_SHA="${KASMVNC_SHA256_ARM64}" ;; \
        *) echo "unsupported TARGETARCH ${TARGETARCH}"; exit 1 ;; \
    esac; \
    cd /tmp; \
    curl -fsSL -o kasmvnc.deb "https://github.com/kasmtech/KasmVNC/releases/download/v${KASMVNC_VERSION}/kasmvncserver_ubuntu_noble_${KASMVNC_VERSION}_${TARGETARCH}.deb"; \
    echo "${K_SHA}  kasmvnc.deb" | sha256sum -c -; \
    mkdir kx; dpkg-deb -x kasmvnc.deb kx; \
    install -m 755 kx/usr/bin/Xkasmvnc /usr/local/bin/Xvnc; \
    rm -rf /usr/local/share/kasmvnc/www; \
    cp -a kx/usr/share/kasmvnc/www /usr/local/share/kasmvnc/www; \
    rm -rf kasmvnc.deb kx; \
    if ldd /usr/local/bin/Xvnc | grep 'not found'; then echo "KasmVNC ${KASMVNC_VERSION}: missing shared libraries"; exit 1; fi; \
    /usr/local/bin/Xvnc -version 2>&1 | tee /tmp/xvnc-version; \
    grep -qE "KasmVNC ${KASMVNC_VERSION}[. ]" /tmp/xvnc-version; \
    rm -f /tmp/xvnc-version

LABEL wsu.kasmvnc.version="${KASMVNC_VERSION}"

# ---- 7. pre-warm the Gazebo Fuel cache (offline simulation) -------------------
# The TB3 worlds <include> Ground Plane and Sun from https://fuel.gazebosim.org;
# HW6 also needs Construction Cone and Fire Hydrant. docker/prewarm-fuel.sh
# downloads them (versions pinned) once at build time into me485's cache
# (~/.gz/fuel). Add further models there (this stays a late layer on purpose).
COPY docker/prewarm-fuel.sh /usr/local/bin/wsu-prewarm-fuel
RUN chmod +x /usr/local/bin/wsu-prewarm-fuel
USER me485
RUN HOME=/home/me485 /usr/local/bin/wsu-prewarm-fuel
USER root

# ---- 8. leave the image with LIVE apt sources ---------------------------------
# Everything above was installed from the pinned snapshots. Put the original
# Ubuntu archive/ports sources (+ docker.list) back and point apt at the live
# packages.ros.org (vendored key, expires 2030-06-01) so students can
# `sudo apt update && sudo apt install ...` later. NOTE: a plain
# `apt upgrade` in a running container therefore moves to current packages and
# leaves the pinned snapshot; the image itself stays reproducible.
RUN set -eux; \
    cp -a /usr/share/wsu-apt-orig/sources.list /etc/apt/sources.list; \
    mv /usr/share/wsu-apt-orig/docker.list /etc/apt/sources.list.d/docker.list; \
    rm -f /etc/apt/sources.list.d/ros2-snapshot.sources /usr/share/keyrings/ros-snapshots-archive-keyring.gpg; \
    printf '%s\n' \
        'Types: deb' \
        'URIs: http://packages.ros.org/ros2/ubuntu' \
        'Suites: noble' \
        'Components: main' \
        'Signed-By: /usr/share/keyrings/ros-archive-keyring.gpg' \
        > /etc/apt/sources.list.d/ros2.sources; \
    rm -rf /usr/share/wsu-apt-orig /var/lib/apt/lists/* /tmp/* /var/tmp/*

# ports and volumes
EXPOSE 3000 22
VOLUME /config
