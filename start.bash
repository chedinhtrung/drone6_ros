source ./install/setup.bash

# send in a background thread, so slow wifi cannot block the nodes (Fast DDS only)
export RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS

trap 'pkill -P $$; pkill -f "fcbridge/bridge|camera/camera_node"' EXIT

SINK="192.168.0.104"
PORT="50001"

# cores 6-7 are the fast ones, keep them free for OpenVINS
taskset -c 0-5 ros2 run fcbridge bridge & 

taskset -c 0-5 ros2 run camera camera_node &

sleep 3

taskset -c 6,7 ros2 run ov_msckf run_subscribe_msckf --ros-args -r __ns:=/ov_msckf \
  -p config_path:=$PWD/config/openvins/estimator_config.yaml \
  -p try_zupt:=true \
  -p num_opencv_threads:=2 \
  -p publish_global_to_imu_tf:=false \
  -p publish_calibration_tf:=false \
  -p verbosity:=DEBUG 2>&1 | tee ~/vio.log

# old video stream to the workstation, cannot run together with camera_node
# sudo v4l2-ctl -d /dev/video0 \
#   --set-fmt-video=width=1280,height=960,pixelformat=MJPG \
#   --set-parm=60 \
#   --stream-mmap=2 \
#   --stream-to=- \
# | gst-launch-1.0 -v \
#   fdsrc do-timestamp=true \
#   ! 'image/jpeg,framerate=60/1' \
#   ! jpegparse \
#   ! queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream \
#   ! rtpjpegpay pt=26 mtu=1200 \
#   ! udpsink host="$SINK" port="$PORT" sync=false async=false