
import cv2 
import numpy as np 
  
  
# Read image 
image = cv2.imread("cube_spotter/src/images/depth.png") 
print(image.shape)
  
# Select ROI 
r = cv2.selectROI("select the area", image) 

[Top_Left_X, Top_Left_Y, Width, Height] = r
print(f"Top Left X: {Top_Left_X}, Top Left Y: {Top_Left_Y}, Width: {Width}, Height: {Height}")
  
# # Crop image 
# cropped_image = image[int(r[1]):int(r[1]+r[3]),  
#                       int(r[0]):int(r[0]+r[2])] 
  
# # Display cropped image 
# cv2.imshow("Cropped image", cropped_image) 
cv2.waitKey(0) 
