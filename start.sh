
gnome-terminal --tab -- bash -c "roscore; exec bash"
sleep 2
source /home/nvidia/jihousai/chajian/devel/setup.bash 
gnome-terminal --tab -- bash -c "python3 /home/nvidia/jihousai/onsite-structured-test-master/main.py; exec bash"

