FROM ros:jazzy-ros-base

SHELL ["/bin/bash", "-c"]
WORKDIR /ws

# Önce yalnız package.xml'ler: bağımlılık katmanı kaynak değişince yeniden kurulmaz.
COPY src/otonom_arayuz/package.xml src/otonom_arayuz/
COPY src/otonom_cekirdek/package.xml src/otonom_cekirdek/
COPY src/otonom_dugumler/package.xml src/otonom_dugumler/
COPY src/otonom_bringup/package.xml src/otonom_bringup/
RUN apt-get update \
 && rosdep update --rosdistro jazzy \
 && rosdep install --from-paths src --ignore-src -y \
 && rm -rf /var/lib/apt/lists/*

COPY src ./src
RUN source /opt/ros/jazzy/setup.bash \
 && colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo

CMD source /opt/ros/jazzy/setup.bash && source install/setup.bash \
 && colcon test --event-handlers console_direct+ \
 && colcon test-result --verbose
