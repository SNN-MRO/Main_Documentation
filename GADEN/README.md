# GADEN

## HOW TO USE
Original GADEN workspace (but already modified for some stuff to work):     https://drive.google.com/file/d/1TPXcVk0j9vAChbah9DgnmBaZulpzGvSu/view?usp=sharing   
## RAISA x GADEN
### Part 1. Getting the urdf model in rviz & gazebo   
❗for first time checking the urdf, use this tutorial and files     
https://github.com/SNN-MRO/raisa_urdf/tree/main   
- raisa URDF result (rviz)
<img width="640" height="420" alt="image" src="https://github.com/user-attachments/assets/8e3af9bd-0637-4a55-8ae7-12c9035fb5e3" />

to run in gazebo:
```
ros2 launch raisa_urdf_description gazebo.launch.py
```
<img width="640" height="420" alt="image" src="https://github.com/user-attachments/assets/4bb18248-5735-4f3c-ae55-046290a341af" />

### Part 2. Model in CoppeliaSim
<img width="640" height="430" alt="image" src="https://github.com/user-attachments/assets/9b6c407a-ca8f-4f5e-836d-2681c3e3aab3" />
<img width="640" height="430" alt="image" src="https://github.com/user-attachments/assets/25758bbd-cd28-4426-b014-472b1b0df40d" />

## Part 3. Integrating Coppelia to ROS
- run Coppelia with this command
```
ros2 launch coppelia_ros2_pkg coppeliaSim.launch coppelia_scene_path:=/home/zalv/Documents/SNN-GSL/snn-gsl/src/GSL/Environment_config/GrGSL_RA-L_2021/Exp_C/coppeliaScene.ttt
```
- From Coppelia, import the URDF of raisa from menu: ```Modules -> Importers -> URDF importer```
- Change the robot joint wheels setting to ```cylic``` and ```velocity``` (instead of position)    
<img width="640" height="290" alt="image" src="https://github.com/user-attachments/assets/065abf47-7206-47af-94a7-0710b3c8edaa" />

- add child script (```Add -> Script -> Simulation -> Non Threaded```) 
- test velocity from ROS using
```
ros2 topic pub /RAISA_base_link/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.7, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```
since x = 0.7 then robot should move forward.  

