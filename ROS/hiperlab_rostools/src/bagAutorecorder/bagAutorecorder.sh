#!/bin/bash
exit_script() {
	echo "Exiting"
	trap - INT TERM
	rosnode kill /autorecord_bag
	kill -- -$$
}

trap exit_script INT TERM

while true
do
	for i in 1 2 3 4 5 6
	do
		echo 'Starting recording ~/.ros/log/autorecord'$i
		rosbag record -a --duration=10m -O ~/.ros/log/autorecord$i __name:=autorecord_bag
	done
done
