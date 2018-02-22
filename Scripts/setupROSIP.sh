export ROS_MASTER_URI=http://169.254.66.244:11311
export ROS_IP=$(ifconfig enp5s0f1 | grep -Eo 'inet (addr:)?([0-9]*\.){3}[0-9]*' | grep -Eo '([0-9]*\.){3}[0-9]*' | grep -v '127.0.0.1')
