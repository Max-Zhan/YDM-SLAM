#!/usr/bin/env bash

# Incremental build helper.
# Usage:
#   ./build.sh                 # default behavior (thirdparty + vocabulary + rgbd targets)
#   ./build.sh rgbd            # only build rgbd targets (incremental)
#   YDM_SKIP_THIRDPARTY=1 ./build.sh        # skip thirdparty (incremental)
#   YDM_SKIP_VOCAB=1 ./build.sh             # skip ORB vocabulary extraction

set -u

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

BUILD_MODE="${1:-all}"
SKIP_THIRDPARTY="${YDM_SKIP_THIRDPARTY:-0}"
SKIP_VOCAB="${YDM_SKIP_VOCAB:-0}"
WITH_ROS="${YDM_WITH_ROS:-0}"

echo "Build mode: ${BUILD_MODE}"

build_thirdparty() {
	echo "Configuring and building Thirdparty/DBoW2 ..."

	cd "$ROOT_DIR/Thirdparty/DBoW2"
	mkdir -p build
	cd build
	cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
	cmake --build . -- -j

	echo "Configuring and building Thirdparty/g2o ..."

	cd "$ROOT_DIR/Thirdparty/g2o"
	mkdir -p build
	cd build
	cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
	cmake --build . -- -j

	echo "Configuring and building Thirdparty/Sophus ..."

	cd "$ROOT_DIR/Thirdparty/Sophus"
	mkdir -p build
	cd build
	cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
	cmake --build . -- -j
}

build_vocab() {
	if [[ "$SKIP_VOCAB" == "1" ]]; then
		echo "Skipping vocabulary extraction (YDM_SKIP_VOCAB=1)."
		return
	fi

	if [[ -f "$ROOT_DIR/Vocabulary/ORBvoc.txt" ]]; then
		echo "Vocabulary already extracted: Vocabulary/ORBvoc.txt"
		return
	fi

	echo "Uncompress vocabulary ..."
	cd "$ROOT_DIR/Vocabulary"
	tar -xf ORBvoc.txt.tar.gz
}

build_project() {
	echo "Configuring and building YDM-SLAM ..."
	mkdir -p "$ROOT_DIR/build"
	cd "$ROOT_DIR/build"
	ROS_FLAG=""
	if [[ "$WITH_ROS" == "1" ]]; then
		ROS_FLAG="-DYDM_WITH_ROS=ON"
		echo "ROS enabled: -DYDM_WITH_ROS=ON"
	fi
	cmake .. -DCMAKE_BUILD_TYPE=Release ${ROS_FLAG}
	cmake --build . --target rgbd_tum -- -j4
	cmake --build . --target flow_infer -- -j4
	if [[ "$WITH_ROS" == "1" ]]; then
		cmake --build . --target rgbd_ros -- -j4
	fi
}

build_ros_ws() {
	echo "Building ROS workspace (ros_ws) ..."
	cd "$ROOT_DIR/ros_ws"
	catkin_make
	
	# Ensure ydm_exploration_planner is built (catkin sometimes misses it)
	if [[ -d "$ROOT_DIR/ros_ws/src/ydm_exploration_planner" ]]; then
		echo "Ensuring ydm_exploration_planner is built..."
		mkdir -p "$ROOT_DIR/ros_ws/build/ydm_exploration_planner"
		cd "$ROOT_DIR/ros_ws/build/ydm_exploration_planner"
		cmake ../../src/ydm_exploration_planner \
			-DCATKIN_DEVEL_PREFIX=../../devel \
			-DCATKIN_ENABLE_TESTING=OFF
		make -j4
	fi
}

if [[ "$BUILD_MODE" == "rgbd" ]]; then
	# RGB-D only: keep it fast and incremental.
	SKIP_THIRDPARTY=1
fi

if [[ "$SKIP_THIRDPARTY" != "1" ]]; then
	build_thirdparty
else
	echo "Skipping thirdparty build (YDM_SKIP_THIRDPARTY=1)."
fi

build_vocab

build_project

if [[ "$WITH_ROS" == "1" ]]; then
	build_ros_ws
fi

exit 0

echo "Configuring and building Thirdparty/DBoW2 ..."


