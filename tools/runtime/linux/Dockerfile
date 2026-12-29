# Where the Linux runtime is built (tools/runtime/linux/build.sh): glibc 2.28,
# so it runs on every distribution since 2018 and in Steam's own runtimes,
# with a current GCC whose newer libstdc++ parts are linked in.
FROM almalinux:8
RUN dnf install -y -q dnf-plugins-core epel-release \
 && dnf config-manager --set-enabled powertools \
 && dnf install -y -q gcc-toolset-14-gcc-c++ gcc-toolset-14-libstdc++-devel \
      cmake make git patch python3 zlib-devel \
      libX11-devel libXext-devel libXcursor-devel libXi-devel libXrandr-devel \
      libXScrnSaver-devel libXtst-devel libXfixes-devel alsa-lib-devel \
      pulseaudio-libs-devel pipewire-devel wayland-devel wayland-protocols-devel \
      libxkbcommon-devel mesa-libEGL-devel systemd-devel dbus-devel \
 && dnf clean all
