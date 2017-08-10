10-08-2017
CG ctrl in yz direction
limit the velocity of all 3 hip joints (0.25*qd)
3.5 cg vel works fine
ctrl_u should be negative all the time
************* Another technique *************
Limit the qd velocity sent to the TIP model to 2.5
Change the direction of the velocity for hip joints 
Also exponentially increase the gains for the end-effector


CG ctrl in xyz direction
no need to limit the velocity of the hip joints
works fine with all the velocities.


