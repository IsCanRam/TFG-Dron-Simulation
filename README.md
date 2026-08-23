# TFG-Dron-Simulation
MATLAB simulation code for geometric planning and continuous trajectory control of multi-drone swarms. Bachelor's Thesis in Industrial Electronic Engineering and Automation (Universitat Rovira i Virgili).

# Multi-Drone Simulation and Continuous Trajectory Control
This repository contains the MATLAB source code developed for my Bachelor's Thesis (TFG) in Industrial Electronic Engineering and Automation at Univeritat Rovira i Virgili (URV).

The project focuses on applying object-oriented programming (OOP) for the kinematic simulation, geometric planning, and continuous trajectory control of drone swarms.

To facilitate the evaluation and reproduction of the different experiments, the execution is divided into two main scripts. They share the same underlying classes (Drone, Controller, etc.) but are configured for different testing scenarios:

**`main_complete.m`**: The core version of the project. It includes the full complexity of the multi-drone path planning, safety distance maintenance, and the complete set of formation topologies. This script generates detailed plots for every simulation, displaying state variables such as the position of all axes over time, angular position, and torque. Note that running a simulation with more than 3 drones using this script can visually saturate the graphs due to the massive amount of data being plotted simultaneously.

* **`main_only_3d_graph.m`**: A version tailored specifically for visualizing the 3D environment without the additional data plots mentioned above. It focuses solely on the 3D simulation graphics and includes boolean toggles to customize the visual output. With these toggles, you can hide the theoretical reference trajectory, remove the trail left by the drones, or draw a connecting line between the vehicles in the swarm to clearly see the geometric formation figure during the animation.

# Configuration & How to use

To test different scenarios, you can easily modify the initial parameters located at the top of the 'main' scripts. You don't need to dive into the class definitions.

**Key variables to modify:**
* `NumberOfDrones`: Define the amount of vehicles in the swarm (e.g, `4`,`10`).
* MultiDronePlanner(NumberOfDrones,waypointsMatrix,`geometric formation`,`distance of security`): On geometric formation you can specify between these options: `triangle`,`square`,`circ`,`V`,`linear`. In distance of security you can put a number of meters you want to space the drones (e.g, `1`,`3`), There is a limit on 1 meter that you can change in the `MultiDronePlanner.m` class, in a variable named `minSpacing`.
* selection=typofpath(`type of path`): This variable can be changed into `1`, `2` or `3`. Each of this numbers refers to: "point2point","interpolation","linear". These are the main controls you can choose.
* `Animation`: You can turn on or off the animation, without animation you will see the final traject of the drones, with it, you will se a representation on time of the path choosed.
* `timeEnd`: Here you have the limit of time you can settle. If you want to do two or three points, you will need less time than for maybe ten diferent points. You can change the max time used in the simulation.

**Special variables**
In the `main_only_3d_graph.m`, you can choose some parameters to be able to see or not the diferent parts of the animation.
* `show_main_path`: turning true/false, you can toggle the trajectory's line.
* `show_drone_paths`: turning true/false, you can toggle the lines that the drones do in all the trajectory.
* `show_formation_line`; turning true/false, you can toggle a line connecting the drones. 

**For changing special parameters**
If you want to change the trajectory, the controller parameters, or the drone base parameters, such as arm length or mass. You should follow this steps.
  1. Load one of the .m files that you want to change. For example, if you want to change the waypoints, load it, and in the workspace you will be able to see the information in the waypoints.
  2. Change the values, add or erase the ones you want. You will see in the command window that the changes are being made.
  3. When you finish changing the different parameters, writte in the command window:
     save `name_of_the_file_you_want.mat` (e.g, waypoints_for_testing)
  4. At the start of the main, you will see load(...). Change the name of the one you changed to your new archive's one. For example, if you changed the waypoints, you have to change the last one that is:
      load(waypoints*****.mat);
      into:
      load(waypoints_for_testing);  

## Requirements
* MATLAB (R2023b or newer recommended)
* No external physical modules are required; all kinematic and graphical validation is generated natively via MATLAB's 3D figures.

## Author
**Isaac Canetti Ramon**
