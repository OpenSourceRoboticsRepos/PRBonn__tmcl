# TMCL (PRBonn/tmcl) - "Robust Onboard Localization in Changing Environments
# Exploiting Text Spotting" (Zimmerman et al., IROS 2022), replication image.
#
# Contents: ROS Noetic + OpenCV 4.5.5 built from source (the code needs the
# cv::dnn TextDetectionModel_DB / TextRecognitionModel API, Noetic ships 4.2),
# the ncore C++ library + GTest suites, the catkin workspace (nmcl_ros nodes,
# with vision_opencv/cv_bridge rebuilt against OpenCV 4.5 as the README says),
# the three off-the-shelf text-spotting ONNX models from the README, and a
# headless benchmark (docker/demo) that compares plain MCL with MCL+Text using
# the authors' own NMCLEngine on the bundled GMapping floor map + text maps.
#
# Build:   docker build --progress=plain -t osrr/prbonn__tmcl:demo .
#
# Run the default demo (unit tests + CPU text spotting + ROS smoke test + MCL vs MCL+Text, ~17 min):
#          docker run --rm --name osrr_tmcl -e ROS_DOMAIN_ID=228 osrr/prbonn__tmcl:demo
#   options (env): NSEQ=10 PARTICLES="300 1000" SEQ_SECONDS=200 SKIP_TESTS=0
#          docker run --rm --name osrr_tmcl -e NSEQ=5 -e PARTICLES=300 osrr/prbonn__tmcl:demo
#
# Other entry points:
#          docker run --rm osrr/prbonn__tmcl:demo /ws/tmcl/ncore/build/bin/NMCLUnitTests
#          docker run --rm osrr/prbonn__tmcl:demo /ws/tmcl/ncore/build/bin/TextRecoDemo <image>
#          docker run --rm -it osrr/prbonn__tmcl:demo bash   # catkin ws sourced; roscore on 11528
#
# The authors' recorded sequences (textgtmerged.pickle files used by
# ncore/nengine/tst/main.cpp) were never published, so the demo uses simulated
# sequences (see docker/demo/SynthTextMCL.cpp and CLAUDE.md).

FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
ARG JOBS=3
ARG OPENCV_VERSION=4.5.5

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git wget curl ca-certificates unzip \
        nlohmann-json3-dev libgtest-dev libeigen3-dev libboost-all-dev python3-dev \
        libjpeg-dev libpng-dev libtiff-dev \
        ros-noetic-gmapping ros-noetic-amcl ros-noetic-map-server \
    && rm -rf /var/lib/apt/lists/*

# ---- OpenCV 4.5.5 (minimal module set incl. dnn) into /usr/local ----------------
RUN cd /tmp && wget -q https://github.com/opencv/opencv/archive/refs/tags/${OPENCV_VERSION}.tar.gz \
    && tar xzf ${OPENCV_VERSION}.tar.gz && rm ${OPENCV_VERSION}.tar.gz \
    && cmake -S opencv-${OPENCV_VERSION} -B ocv-build -DCMAKE_BUILD_TYPE=Release \
         -DCMAKE_INSTALL_PREFIX=/usr/local \
         -DBUILD_LIST=core,imgproc,imgcodecs,highgui,videoio,dnn,features2d,flann,calib3d \
         -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_DOCS=OFF \
         -DBUILD_opencv_python2=OFF -DBUILD_opencv_python3=OFF -DBUILD_JAVA=OFF \
         -DWITH_CUDA=OFF -DWITH_GTK=OFF -DWITH_QT=OFF -DWITH_FFMPEG=OFF -DWITH_GSTREAMER=OFF \
         -DWITH_IPP=OFF -DWITH_ITT=OFF -DWITH_OPENCL=OFF -DWITH_PROTOBUF=ON -DBUILD_PROTOBUF=ON \
    && cmake --build ocv-build -j${JOBS} && cmake --install ocv-build \
    && rm -rf /tmp/opencv-${OPENCV_VERSION} /tmp/ocv-build && ldconfig
ENV OpenCV_DIR=/usr/local/lib/cmake/opencv4

# ---- text spotting models listed in the README (public Google Drive files) -------
RUN mkdir -p /opt/tmcl_models && cd /opt/tmcl_models \
    && for p in "12diBsVJrS9ZEl6BNUiRp9s0xPALBS7kt crnn_cs.onnx" \
                "1oKXxXKusquimp7XY1mFvj9nwLzldVgBR alphabet_94.txt" \
                "1vY_KsDZZZb_svd5RT6pjyI8BS1nPbBSX DB_IC15_resnet18.onnx"; do \
         set -- $p; curl -fsSL -o "$2" "https://drive.usercontent.google.com/download?id=$1&export=download&confirm=t"; \
       done && ls -la && test $(stat -c %s crnn_cs.onnx) -gt 1000000 && test $(stat -c %s DB_IC15_resnet18.onnx) -gt 1000000

COPY ncore /ws/tmcl/ncore
COPY ros1_ws /ws/tmcl/ros1_ws
WORKDIR /ws/tmcl

# ---- ncore (static libs + GTest suites) ------------------------------------------
# Test executables list ${OpenCV_LIBS} before the static ncore libs; Ubuntu's default
# --as-needed then drops OpenCV -> link with --no-as-needed.
# The NDL test expects data/text/textspotting.config with the model paths: generate it.
RUN sed -e 's#/home/nickybones/Code/OmniNMCL/ncore/data/text/#/opt/tmcl_models/#' \
        ncore/data/config/textspotting.config > ncore/data/text/textspotting.config \
    && cmake -S ncore -B ncore/build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=1 -DOpenCV_DIR=${OpenCV_DIR} \
         -DCMAKE_EXE_LINKER_FLAGS=-Wl,--no-as-needed \
    && cmake --build ncore/build -j${JOBS} \
    && ls ncore/build/bin ncore/build/lib \
    # nmcl_ros links libNRDL.a, ncore produces libNDL.a
    && ln -s libNDL.a ncore/build/lib/libNRDL.a

# ---- catkin workspace: vision_opencv (cv_bridge) against OpenCV 4.5 + nmcl_ros ----
RUN git clone --depth 1 -b noetic https://github.com/ros-perception/vision_opencv.git /ws/tmcl/ros1_ws/src/vision_opencv \
    && sed -i 's/find_package(OpenCV 4 QUIET/find_package(OpenCV 4.5 QUIET/; s/set(_opencv_version 4)/set(_opencv_version 4.5)/' \
         ros1_ws/src/vision_opencv/cv_bridge/CMakeLists.txt \
    && sed -i 's/find_package(OpenCV REQUIRED)/find_package(OpenCV 4.5 REQUIRED)/' \
         ros1_ws/src/vision_opencv/image_geometry/CMakeLists.txt \
    && grep -n "OpenCV" ros1_ws/src/vision_opencv/cv_bridge/CMakeLists.txt | head -5 \
    && /bin/bash -c "source /opt/ros/noetic/setup.bash && cd ros1_ws && \
         catkin_make -j${JOBS} -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR=${OpenCV_DIR} -DCMAKE_EXE_LINKER_FLAGS=-Wl,--no-as-needed" \
    && ls ros1_ws/src/nmcl_ros/results/bin

# ---- headless demo -----------------------------------------------------------------
COPY . /ws/tmcl
RUN cmake -S docker/demo -B docker/demo/build -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR=${OpenCV_DIR} \
    && cmake --build docker/demo/build -j${JOBS} \
    && cp docker/demo/build/SynthTextMCL docker/demo/build/TextRecoDemo ncore/build/bin/

ENV ROS_MASTER_URI=http://localhost:11528
RUN echo "source /opt/ros/noetic/setup.bash && source /ws/tmcl/ros1_ws/devel/setup.bash" >> /root/.bashrc
CMD ["/bin/bash", "/ws/tmcl/docker/demo/run_demo.sh"]
