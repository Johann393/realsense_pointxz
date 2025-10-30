#!/usr/bin/env python3
import rospy
import numpy as np
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import Trigger, TriggerResponse

coeficientes_do_plano = None
colunas_dados = None  

def coeffs_callback(msg: Float32MultiArray):
    global coeficientes_do_plano
    if len(msg.data) >= 4:
        coeficientes_do_plano = msg.data

def columns_callback(msg: Float32MultiArray):
    global colunas_dados
    colunas_dados = msg.data

def altura_plano(x, z, a, b, c, d):
    if abs(b) < 1e-6:
        return 0.0
    return -(a * x + c * z + d) / b


def parse_columns_data(data):
    if not data or len(data) < 1:
        return [], []

    idx = 0
    n_pos = int(data[idx])
    idx += 1

    pos = []
    for _ in range(n_pos):
        y = data[idx]
        z = data[idx + 1]
        pos.append((y, z))
        idx += 2

    if idx >= len(data):
        return pos, []

    n_neg = int(data[idx])
    idx += 1
    neg = []
    for _ in range(n_neg):
        y = data[idx]
        z = data[idx + 1]
        neg.append((y, z))
        idx += 2

    return pos, neg


def filtrar_colunas_altas(candidatos, coef_plano, lado, h_min=0.05):
    if not candidatos:
        return []

    a, b, c, d = coef_plano
    x_lado = 0.18 * lado
    filtrados = []

    for (y, z) in candidatos:
        y_plano = altura_plano(x_lado, z, a, b, c, d)
        delta_y = y - y_plano
        if delta_y > h_min:  
            filtrados.append((y, z, delta_y))

    return filtrados


def escolher_waypoint(filtrados, coef_plano, lado):
    a, b, c, d = coef_plano
    x_lado = 0.18 * lado      #deslocamento de x +0.18 m e -0.18 m
    dist_segura = 0.20        #distância de segurança ao obstáculo 
    dist_param = 0.5          #distância param. do código anterior

    teta = np.arccos(abs(b) / np.sqrt(a**2 + b**2 + c**2))
    k = 0.2
    d_min = k * np.cos(teta)
    d_max = (dist_param + k) * np.cos(teta)

    if not filtrados: #obstáculo não detectado
        d_wp = d_max
    else:
        d_obs = np.array([z for (_, z, _) in filtrados])
        d_obs_min = np.min(d_obs)
        d_obs_max = np.max(d_obs)

        #aq ele decide o waypoint
        if d_obs_min < dist_segura:
            #obstáculo muito perto → pisar depois
            d_wp = min(d_obs_max + dist_segura, d_max)
        elif d_obs_min > d_max:
            #obstáculo muito longe → pisar no máximo
            d_wp = d_max
        else:
            #obstáculo intermediário → em cima no meio
            d_wp = ((d_obs_max + d_obs_min)/2)

    # --- Calcula altura y do plano nesse ponto ---
    # note que usamos x_lado (o pé está deslocado lateralmente)
    y_wp = altura_plano(x_lado, d_wp, a, b, c, d)
    z_wp = d_wp
    return (x_lado, y_wp, z_wp)

def handle_waypoint_request(req):
    global coeficientes_do_plano, colunas_dados

    if coeficientes_do_plano is None or colunas_dados is None:
        return TriggerResponse(success=False, message="Sem dados suficientes (plano/colunas).")

    coef = coeficientes_do_plano
    candidatos_pos, candidatos_neg = parse_columns_data(colunas_dados)

    filtrados_pos = filtrar_colunas_altas(candidatos_pos, coef, lado=+1, h_min=0.05)
    filtrados_neg = filtrar_colunas_altas(candidatos_neg, coef, lado=-1, h_min=0.05)

    if filtrados_pos:
        mean_delta_pos = np.mean([d for (_, _, d) in filtrados_pos])
    else:
        mean_delta_pos = 0.0
    if filtrados_neg:
        mean_delta_neg = np.mean([d for (_, _, d) in filtrados_neg])
    else:
        mean_delta_neg = 0.0

    rospy.loginfo(f"[WAYPOINT SERVICE] filtrados_pos: {len(filtrados_pos)}, mean_delta={mean_delta_pos:.3f}")
    rospy.loginfo(f"[WAYPOINT SERVICE] filtrados_neg: {len(filtrados_neg)}, mean_delta={mean_delta_neg:.3f}")

    wp_left = escolher_waypoint(filtrados_neg, coef, lado=-1)
    wp_right = escolher_waypoint(filtrados_pos, coef, lado=+1)

    msg = (
        f"Waypoint esquerdo: x={wp_left[0]:.2f}, y={wp_left[1]:.3f}, z={wp_left[2]:.3f}\n"
        f"Waypoint direito:  x={wp_right[0]:.2f}, y={wp_right[1]:.3f}, z={wp_right[2]:.3f}"
    )

    rospy.loginfo(msg)
    return TriggerResponse(success=True, message=msg)

if __name__ == "__main__":
    rospy.init_node("footstep_waypoint_service")

    rospy.Subscriber("/plane_coefficients", Float32MultiArray, coeffs_callback, queue_size=1)
    rospy.Subscriber("/footstep_columns", Float32MultiArray, columns_callback, queue_size=1)

    srv = rospy.Service("/footstep_waypoint_service", Trigger, handle_waypoint_request)

    rospy.loginfo("Serviço /footstep_waypoint_service pronto (usa /plane_coefficients e /footstep_columns).")
    rospy.spin()
