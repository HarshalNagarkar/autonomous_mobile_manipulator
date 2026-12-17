from math import pi,acos,atan2,sin,cos
# Coordinates refer to the base at startup. The stations stand .80 m beyond each dock.
A=(0.,0.,0.)
B=(3.8,0.,0.)
C=(0.,3.8,pi/2)
BLOCKS=[(1.83,.08,.79,.82),(1.92,1.90,.87,.84),(.04,1.83,.83,.82)]
TABLES=[(4.6,0.),(0.,4.6)]
ARM=['shoulder','elbow','wrist']
FINGERS=['left_finger_joint','right_finger_joint']
HOME=[0.,0.,0.]
CARRY=[-.42,1.73,pi-1.31]
def reach(x,z):
    # Positive pitch rotates a link from vertical toward the front.
    u,v=x-.04,z+.15-.54
    b=acos((u*u+v*v-.46**2-.44**2)/(2*.46*.44))
    a=atan2(u,v)-atan2(.44*sin(b),.46+.44*cos(b))
    return [a,b,pi-a-b]
