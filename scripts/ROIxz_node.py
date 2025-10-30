#!/usr/bin/env python3

import rospy
import numpy as np
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32MultiArray

coeficientes_do_plano = None
ultimos_pontos = None


def pc_callback(msg: PointCloud2):
    global ultimos_pontos
    pts = np.array(list(pc2.read_points(msg, skip_nans=True, field_names=("x", "y", "z"))))
    ultimos_pontos = pts if pts.size > 0 else None
    if pts is None or pts.size == 0:
        rospy.logwarn_throttle(5, "PointCloud vazia")


def coeffs_callback(msg: Float32MultiArray):
    global coeficientes_do_plano
    if len(msg.data) >= 4:
        coeficientes_do_plano = msg.data


def altura_plano(x, z, a, b, c, d):
    if abs(b) < 1e-6:
        return 0.0
    return -(a * x + c * z + d) / b


def detectar_colunas():
    global ultimos_pontos, coeficientes_do_plano
    
    if coeficientes_do_plano is None or ultimos_pontos is None:
        return [], []

    a, b, c, d = coeficientes_do_plano
    candidatos_pos = []
    candidatos_neg = []

    for x, y, z in ultimos_pontos:
        if not (0.17 <= x <= 0.19 or -0.19 <= x <= -0.17):
            continue
        
        distancia_parametro = 0.5  
        y_threshold = 0.25
        
        # ponto O' é a projeção da origem no plano
        denom = a**2 + b**2 + c**2
        y_proj = -b * d / denom
        z_proj = -c * d / denom

       
        l = np.sqrt((y_proj)**2 + (z_proj)**2)
        k = l * np.tan(teta)

        # Ângulo entre o plano e o solo (em radianos)
        teta = np.arccos(abs(b) / np.sqrt(a**2 + b**2 + c**2))


        # distâncias mín e máx (do desenho)
        d_min = k * np.cos(teta)
        d_max = (distancia_parametro + k) * np.cos(teta)
        # ---------------------------------------------------------------

        # diferença entre ponto e plano (altura)

        if d_min < y < d_max:
            if x > 0:
                candidatos_pos.append((y, z))
            else:
                candidatos_neg.append((y, z))

    return candidatos_pos, candidatos_neg


if __name__ == "__main__":
    rospy.init_node("footstep_column_publisher")

    rospy.Subscriber("/camera/depth/color/points", PointCloud2, pc_callback, queue_size=1)
    rospy.Subscriber("/plane_coefficients", Float32MultiArray, coeffs_callback, queue_size=1)

    pub = rospy.Publisher("/footstep_columns", Float32MultiArray, queue_size=1)

    rate = rospy.Rate(10)  # 10 Hz

    rospy.loginfo("Nó /footstep_column_publisher iniciado. Publicando em /footstep_columns")

    while not rospy.is_shutdown():
        pos, neg = detectar_colunas()

        msg = Float32MultiArray()
        # estrutura: [n_pos, y1, z1, y2, z2, ..., n_neg, y1, z1, ...]
        msg.data = [len(pos)]
        for y, z in pos:
            msg.data.extend([y, z])
        msg.data.append(len(neg))
        for y, z in neg:
            msg.data.extend([y, z])

        pub.publish(msg)

        if pos or neg:
            rospy.loginfo_throttle(2, f"Detectados +x={len(pos)}, -x={len(neg)}")

        rate.sleep()
