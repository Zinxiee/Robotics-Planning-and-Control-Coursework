import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from transformers import pipeline
from PIL import Image as Im
import numpy as np
import requests
import cv2
from cv2 import reprojectImageTo3D


class DepthFinder():
    '''
    This class should give the X, Y, Z coords of the point in the cams coord system. 
    The X-axis points forward from the camera, the Y-axis points to the left of the camera, and the Z-axis points up from the camera.
    The origin of the camera's coordinate system is at the optical center of the camera.
    '''
    
    def __init__(self, pipe, pxl_x = None, pxl_y = None):
        # load pipe
        self.pipe = pipe

        # pixel coords of point we want to find XYZ coords for (u in terms of x-axis, v in terms of y-axis)
        self.u, self.v = pxl_x, pxl_y

        # focal lengths in x and y direction
        self.fx = 651.760354
        self.fy = 652.707229
        # optical center in x and y direction
        self.cx = 297.798112
        self.cy = 211.686368

        self.focal_length = 652.224 # Worked out from camera calibration (is focal length in pixel units?)


        self.camera_matrix = np.array([[651.760354, 0.000000, 297.798112],   
                        [0.000000, 652.707229, 211.686368],
                        [0.000000, 0.000000, 1.000000]])

        self.projection = np.array([[669.932312, 0.000000, 291.750528, 0.000000],
                            [0.000000, 671.071350, 206.404042, 0.000000],
                            [0.000000, 0.000000, 1.000000, 0.000000]])

        # Q = np.array([[1, 0, 0, -width / 2.0],
        #               [0, -1, 0, height / 2.0],
        #               [0, 0, 0, -self.focal_length],  # focal_length should be in pixel units
        #               [0, 0, 1, 0]])

        # Create a CvBridge object for converting ROS images to OpenCV images
        self.bridge = CvBridge()

        # Subscribe to the camera image topic
        image_sub = rospy.Subscriber("/usb_cam/image_raw", Image, self.image_callback)

    def image_callback(self, msg):
        # Convert the ROS image message to an OpenCV image
        self.cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")

        # load image
        # url = 'http://images.cocodataset.org/val2017/000000039769.jpg'
        # image = Image.open(requests.get(url, stream=True).raw)
        # image = Image.open('cube_spotter/src/images/image.png')

        # Convert the OpenCV image to a PIL image
        self.pil_image = Im.fromarray(self.cv_image)

        self.predictions = self.pipe(self.pil_image)
        self.depth = self.predictions["depth"] # 'depth' is a PIL image which visualises the depth estimation result
        self.predicted_depth = self.predictions["predicted_depth"] # 'predicted_depth' is a tensor. It's values are depth in metres for each pixel.

        _, height, width = self.predicted_depth.shape
        print("Central value of predicted_depth:", self.predicted_depth[0][height // 2][width // 2])

        height, width = self.depth.size
        print("Central value of depth:", self.depth.getpixel((height // 2, width // 2)))

        # print(self.predicted_depth.shape, self.depth.size, self.pil_image.size)

        # Convert the PIL image back to an OpenCV image
        self.cv_depth_map = np.array(self.depth)
        # print(cv_depth_map[100][100])
        self.colored_depth_map = cv2.applyColorMap(self.cv_depth_map, cv2.COLORMAP_INFERNO)

        # pixel coords of point we want to find XYZ coords for
        if self.u is None and self.v is None:
            self.u, self.v = width // 2, height // 2

        # Get the depth (Z-coordinate) from the depth map 
        X = self.cv_depth_map[self.v, self.u]

        # Calculate the X and Y coordinates (based on pixel coords and depth)
        Y = (self.u - self.cx) * X / self.fx
        Z = (self.v - self.cy) * X / self.fy

        print(f"X: {X}, Y: {Y}, Z: {Z}")


        # Reproject image to 3D
        # http://amroamroamro.github.io/mexopencv/matlab/cv.reprojectImageTo3D.html # for documentation in regards to params!
        Q = np.array([[1, 0, 0, -width / 2.0],
        [0, -1, 0, height / 2.0],
        [0, 0, 0, -self.focal_length],  # focal_length should be in pixel units
        [0, 0, 1, 0]])

        points_3D = reprojectImageTo3D(self.cv_depth_map, Q)
        # Get 3D coordinates of a point
        x, y, z = points_3D[self.v, self.u]
        print("NEW x, y, z:", x, y, z)

        # Save the image
        cv2.imwrite('cube_spotter/src/images/image.png', self.cv_image)
        cv2.imwrite('cube_spotter/src/images/depth.png', self.cv_depth_map)
        cv2.imwrite('cube_spotter/src/images/colored_depth.png', self.colored_depth_map)

        return X, Y, Z

def main():
    rospy.init_node('image_saver')

    # Model checkpoints:
    checkpoint = "LiheYoung/depth-anything-small-hf" # seems best for zero-shot depth estimation
    # checkpoint = "LiheYoung/depth_anything_metric_depth_indoor.pt"
    # checkpoint = "vinvino02/glpn-nyu"
    # checkpoint = "Intel/dpt-hybrid-midas"

    # Load the model (we only need to load this once, not every time we get an image)
    pipe = pipeline(task="depth-estimation", model=checkpoint) 

    # Create an instance of DepthFinder
    depth_finder = DepthFinder(pipe=pipe)
    # depth_finder.__init__()


    # wait for messages
    rospy.wait_for_message("/usb_cam/image_raw", Image)
    # rospy.spin()




if __name__ == '__main__':
    main()



'''
some problems/solutions regarding depth measurements:
https://github.com/LiheYoung/Depth-Anything/issues/36#issuecomment-1911193147
https://github.com/LiheYoung/Depth-Anything/issues/36#issuecomment-1911319300
'''
