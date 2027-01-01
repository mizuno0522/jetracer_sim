# お試し用: ROS 2 を入れずに sim を動かし、車の見ている画をブラウザに出す (scripts/try_docker.sh)。
# Unity は使わない (OpenCV の簡単な描画)。映像の配信は既製の web_video_server。
FROM ros:humble-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-rmw-cyclonedds-cpp ros-humble-robot-state-publisher ros-humble-cv-bridge \
      ros-humble-web-video-server \
      python3-numpy python3-scipy python3-yaml python3-opencv python3-pytest python3-traitlets \
    && rm -rf /var/lib/apt/lists/*
# 1 台の中だけで通信する
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1
WORKDIR /jetracer_sim
COPY scripts/ scripts/
COPY tools/ tools/
COPY unity/course.json unity/course.json
COPY ros_ws/src/ ros_ws/src/
RUN ./scripts/build.sh
RUN echo "source /jetracer_sim/ros_ws/install/setup.bash" >> /root/.bashrc
CMD ["bash", "-c", "source ros_ws/install/setup.bash; ros2 run web_video_server web_video_server > /tmp/web.log 2>&1 & exec ./scripts/run_sim_local.sh"]
