# Controlled Fall Motion for Humanoids
Dynamic controlled fall motion generating algorithms inspired by Ukemi and Parkour roll motions are developed here to mitigate the damages sustained by a humanoid 
due to its imminent fall over. Two novel controllers using the energy concepts inspired by Ukemi motions are proposed here. The energy concepts considered here 
for the controller are as follows: 

* Energy minimization - minimizing the total energy of the system.

* Energy distribution - distributing the minimized energy over multiple contacts.

* Energy injection - injecting energy into the system to ensure consecutive contacts.

# Controlled Fall Principle (Branch: 4dir_combined_advr_optcon)
## Controller 1 (ES + ED) 
The first controller is a combination of the energy concepts: minimization and distribution. First, an energy shaping based control law for falling motion
generation is developed to minimize energy (ES); second, energy distribution polygon is proposed to distribute the minimized energy over multiple contact points 
by reconfiguring the end-effector pose (ED); and finally, an online whole body control exploiting energy shaping and distribution notions is proposed with a 
single reduced model to make affordable sagittal and lateral falls. Additionally, an orientation control of the arms is employed to reduce possible damages to 
the hands.

## Controller 2 (EIS + RED)
To generate a more dynamic motion a new type of controller was devised by combining all three energy concepts resulting in EIS+RED type controller. The proposed 
method is different due to its following novel traits: determination of critical rolling parameter (CRP) for optimal rolling configuration based on a rolling 
study, online rolling controller (ORC) to compute the suboptimal values for CRP and to regulate the system’s energy, energy-based control actions, and notion
of energy distribution polyhedron (EDPH) to realize the sub-optimal rolling posture. 

## Folders and Files (Branch: old_master)
* src/
     - controlled_fall_mod.cpp - defines controlled fall class with various member functions to compute energy shaping based control law, generate whole body 
                                 motion to distribute energy over multiple contacts, and orient hands in a desired configuration for safe ground contact.
     - controlled_fall_node.cpp - generates a ros node for controlled fall which creates a pointer for the robot model, controlled_fall_mod object, and 
                                  instantiates them.
     - Robot_Model.cpp - member functions of the robot model class are declared in this file. This class is used to carry out various model based kinematic and 
                         dynamic computations using the RBDL library.
     - TIP_Model.cpp - a class to compute the telescopic inverted pendulum dynamics and corresponding control input to minimize the total energy of the system.
     - Energy_Dist_PolyH.cpp - a class that generates the whole-body motion for humanoid using the critical rolling parameters for optimal rolling using the
                               notion of EDPH. The EDPH is constructed using pre-selected hand and torso contacts.
     - Energy_Stepping.cpp - class that integrates single stepping with energy shaping control to handle fall over due to very large disturbances.
                             (not completed yet)
     - General_Func.cpp - includes some general functions such as reading parameter files, saving data, etc.
     - Cubic_Func.cpp - class that includes member functions to generate cubic, spline, and polynomial trajectories.
     - bigman.urdf - urdf file of the humanoid model (WALK-MAN humanoid is used here).
* config/
     - Walkman_Jlimits.txt - includes the upper and lower limits for various joints of the humanoid WALK-MAN.
     - cfall_param.txt - a text file that includes various parameters values used inside the controller.
     - pid_gains*.txt - PID gains for the different joints of the robot.
* msg/
     - energyState.msg - ros message type that is used for publishing the instantaneous energy state of the system.
     - stateCtrl.msg - ros message type that is used for publishing the commanded and current position and velocities of various contacts.
* srv/
     - CtrlFall_Strategies.srv - ros service message type that is used to select the different type of strategies to minimize the fall over damages.
* include/
     - *.h - includes all the header files for the various class objects in src folder.
* launch/
     - controlled_fall.launch - ros launch file to start the controlled fall ros node in the ros server.     