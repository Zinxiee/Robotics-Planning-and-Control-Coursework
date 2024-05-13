
# blocktocam_di = 235
# griptocam_z = 0.057
# griptocam_x = 0.045

# Z = 0.127
# X = 0.039

# blocktocam_X = X + griptocam_x

# blocktocam_z = (((blocktocam_di)**2) - ((blocktocam_X)**2))**(1/2)

# print( blocktocam_X)

# blocktogrip_z = blocktocam_z - griptocam_z

# print(blocktogrip_z)

##
##

#ALL IN METERS 
# diagaonal dis
block_to_camera = 0.153 #READ FROM CODE

#vertical dis 
z_coord = 0.110 # gripper height above base #READ FROM CODE
z_diff = 0.045 # camera height above gripper
height_of_cam = z_coord + z_diff #overal height is the gripper height + camera height above

#pythagorus time 
horizontal_dis_base = ( (block_to_camera)**2 - (height_of_cam)**2 )**(1/2)
x_diff = 0.05
x_coord = 0.087 #READ FROM ROBOT

horizontal_dis_grip = horizontal_dis_base + x_diff + x_coord
print(horizontal_dis_grip*100)