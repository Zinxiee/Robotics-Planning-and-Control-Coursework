import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from PIL import Image as Im
import numpy as np
import cv2
import matplotlib.pyplot as plt
import time
import sys
from cv_bridge import CvBridge, CvBridgeError



class HSVFinder():

    
    def __init__(self):


        # Create a CvBridge object for converting ROS images to OpenCV images
        self.bridge = CvBridge()

        # Subscribe to the camera image topic
        image_sub = rospy.Subscriber("/usb_cam/image_raw", Image, self.image_callback)

        cv2.namedWindow("Trackbars")

        # Now create 6 trackbars that will control the lower and upper range of 
        # H,S and V channels. The Arguments are like this: Name of trackbar, 
        # window name, range,callback function. For Hue the range is 0-179 and
        # for S,V its 0-255.
        cv2.createTrackbar("L - H", "Trackbars", 0, 179, self.nothing)
        cv2.createTrackbar("L - S", "Trackbars", 0, 255, self.nothing)
        cv2.createTrackbar("L - V", "Trackbars", 0, 255, self.nothing)
        cv2.createTrackbar("U - H", "Trackbars", 179, 179, self.nothing)
        cv2.createTrackbar("U - S", "Trackbars", 255, 255, self.nothing)
        cv2.createTrackbar("U - V", "Trackbars", 255, 255, self.nothing)


    def image_callback(self, msg):
        # Convert the ROS image message to an OpenCV image
        try:
            self.cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as e:
            print(e)

        # cv2.imshow("Image window", self.cv_image)

        frame = self.cv_image


        # Flip the frame horizontally (Not required)
        frame = cv2.flip( frame, 1 ) 
        
        # Convert the BGR image to HSV image.
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        
        # Get the new values of the trackbar in real time as the user changes 
        # them
        l_h = cv2.getTrackbarPos("L - H", "Trackbars")
        l_s = cv2.getTrackbarPos("L - S", "Trackbars")
        l_v = cv2.getTrackbarPos("L - V", "Trackbars")
        u_h = cv2.getTrackbarPos("U - H", "Trackbars")
        u_s = cv2.getTrackbarPos("U - S", "Trackbars")
        u_v = cv2.getTrackbarPos("U - V", "Trackbars")
    
        # Set the lower and upper HSV range according to the value selected
        # by the trackbar
        lower_range = np.array([l_h, l_s, l_v])
        upper_range = np.array([u_h, u_s, u_v])
        
        # Filter the image and get the binary mask, where white represents 
        # your target color
        mask = cv2.inRange(hsv, lower_range, upper_range)
    
        # You can also visualize the real part of the target color (Optional)
        res = cv2.bitwise_and(frame, frame, mask=mask)
        
        # Converting the binary mask to 3 channel image, this is just so 
        # we can stack it with the others
        mask_3 = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        
        # stack the mask, orginal frame and the filtered result
        stacked = np.hstack((mask_3,frame,res))
        
        # Show this stacked frame at 40% of the size.
        cv2.imshow('Trackbars',cv2.resize(stacked,None,fx=0.4,fy=0.4))
        
        # If the user presses ESC then exit the program
        key = cv2.waitKey(1)
        if key == 27:
            exit()
        
        # If the user presses `s` then print this array.
        if key == ord('s'):
            
            thearray = [[l_h,l_s,l_v],[u_h, u_s, u_v]]
            print(thearray)
            
            # Also save this array as penval.npy
            np.save('hsv_value',thearray)
            exit()
        
    
    # A required callback method that goes into the trackbar function.
    def nothing(self, x):
        pass



def main(args):
  hsv_finder = HSVFinder()
  rospy.init_node('HSV_finder')
  try:
    rospy.spin()
  except KeyboardInterrupt:
    print("Shutting down")
  cv2.destroyAllWindows()

if __name__ == '__main__':
    main(sys.argv)