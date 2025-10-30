#!/usr/bin/env python3
import rospy
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32MultiArray
import numpy as np
from sklearn.linear_model import RANSACRegressor

def plane_generator(points):         #RANSAC
    points = np.array(points)
    X = points[:, :2]  
    Z = points[:, 2]   
    ransac = RANSACRegressor()
    ransac.fit(X, Z)
    a, b = ransac.estimator_.coef_
    d = ransac.estimator_.intercept_
    c = -1  
    return a, b, c, d

def pointcloud_callback(msg):
    points = np.array(list(pc2.read_points(msg, skip_nans=True, field_names=("x","y","z"))))

    if points.size == 0:
        rospy.logwarn("PointCloud vazia")
        return

    x = points[:, 0]
    y = points[:, 1]
    z = points[:, 2]
    a, b, c, d = plane_generator(points)

    coef_msg = Float32MultiArray()
    coef_msg.data = [a, b, c, d]
    pub.publish(coef_msg)
    rospy.loginfo(f"Coeficientes do plano: {a:.3f}, {b:.3f}, {c:.3f}, {d:.3f}")

if __name__ == "__main__":
    rospy.init_node("plane_segmentator")
    pub = rospy.Publisher("/plane_coefficients", Float32MultiArray, queue_size=1)
    sub = rospy.Subscriber("/camera/depth/color/points", PointCloud2, pointcloud_callback)
    rospy.loginfo("Node plane_segmentator iniciado")
    rospy.spin()



#Z profundide(positivo para frente)
#X para a lateral(positivo para direita)
#Y para vertical(positivo para baixo)