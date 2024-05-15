import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from transformers import pipeline
from PIL import Image as Im
import numpy as np
import requests
import cv2
from cv2 import reprojectImageTo3D
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D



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
    
    def normalize_depth_map(self):
        # Convert the depth map to a numpy array
        depth_array = np.array(self.cv_depth_map, dtype=np.float32)

        # Normalize the depth map
        normalized_depth_map = cv2.normalize(depth_array, None, alpha=0, beta=1, norm_type=cv2.NORM_MINMAX, dtype=cv2.CV_32F)

        # Replace the old depth map with the normalized one
        self.cv_depth_map = normalized_depth_map
        #######################################################XXX DOES NORMALIZING THE DEPTH MAP MAKE SENSE? XXXXXXXXXXX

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

        # print(self.predicted_depth.shape, self.depth.size, self.pil_image.size)
        # self.predicted_depth = (self.predicted_depth - self.predicted_depth.min()) / (self.predicted_depth.max() - self.predicted_depth.min()) * 255.0
        # self.predicted_depth = self.predicted_depth.numpy().astype(np.uint8)
        # self.predicted_depth = np.squeeze(self.predicted_depth)
        # height, width = self.predicted_depth.shape
        # print("Central value of predicted_depth:", self.predicted_depth[height // 2][width // 2])

        height, width = self.depth.size
        # Convert the PIL image back to an OpenCV image
        self.cv_depth_map = np.array(self.depth)
        # print(cv_depth_map[100][100])
        self.colored_depth_map = cv2.applyColorMap(self.cv_depth_map, cv2.COLORMAP_INFERNO)

        # Normalize the depth map
        self.normalize_depth_map()

        # pixel coords of point we want to find XYZ coords for
        if self.u is None and self.v is None:
            self.u, self.v = width // 2, height // 2

        # Get the depth (Z-coordinate) from the depth map 
        X = self.cv_depth_map[self.v][self.u]
        X = self.cv_depth_map[240][320]

        # Calculate the X and Y coordinates (based on pixel coords and depth)
        Y = (self.u - self.cx) * X / self.fx
        Z = (self.v - self.cy) * X / self.fy

        print(f"X: {X}, Y: {Y}, Z: {Z}")

        print(self.cv_depth_map.shape, self.predicted_depth.shape)


        # FIND DISTANCE RATIO: (from known distance)
        table_corner_pxl = (35, 91)
        table_corner_dist = 0.38 # m
        pc_corner_pxl = (557, 110)
        pc_corner_dist = 0.35 # m
        
        # Get the depth (Z-coordinate) from the depth map
        # X_table = self.cv_depth_map[0][table_corner_pxl[1], table_corner_pxl[0]] # y,x ?
        X_table = self.predicted_depth[0][table_corner_pxl[1]][table_corner_pxl[0]]
        print(f"xtable: {X_table}")
        distance_ratio = table_corner_dist / X_table # distance / relative depth
        print("Distance ratio table: ", distance_ratio)
        X_table = self.predicted_depth[0][pc_corner_pxl[1]][pc_corner_pxl[0]]
        print(f"xPC: {X_table}")
        distance_ratio = pc_corner_dist / X_table # distance / relative depth
        print("Distance ratio pc: ", distance_ratio)


        # centre distance meeasurement:
        print("Centre distance measurement: ", distance_ratio * X) 


        # Reproject image to 3D
        # http://amroamroamro.github.io/mexopencv/matlab/cv.reprojectImageTo3D.html # for documentation in regards to params!
        # Q = np.array([[1, 0, 0, -width / 2.0],
        # [0, -1, 0, height / 2.0],
        # [0, 0, 0, -self.focal_length],  # focal_length should be in pixel units
        # [0, 0, 1, 0]])

        # points_3D = reprojectImageTo3D(self.cv_depth_map, Q)

        # fig = plt.figure()

        # # Create a 3D axis
        # ax = fig.add_subplot(111, projection='3d')

        # # Reshape points_3D to 2D arrays for x, y, and z coordinates
        # x = points_3D[:, :, 0].ravel()
        # y = points_3D[:, :, 1].ravel()
        # z = points_3D[:, :, 2].ravel()

        # # Plot the points
        # ax.scatter(x, y, z)

        # # Set labels
        # ax.set_xlabel('X')
        # ax.set_ylabel('Y')
        # ax.set_zlabel('Z')

        # # Show the plot
        # plt.show()

        # # Get 3D coordinates of a point
        # x, y, z = points_3D[self.u, self.v]
        # print("x, y, z:", x, y, z)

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
