"""MT9005 | Vision C270: conos, distancia monocular, centro de puerta y ArUco.

Esta version mantiene el detector HSV del programa previo (perfil ORIGINAL) y
la deteccion ArUco sobre la captura NATIVA. Solo reduce la vista previa.

Parametros medidos de trabajo:
  - Logitech C270: 1280 x 720, camara indice 2.
  - Cono: H=23.5 cm (conos reales); focal vertical EFECTIVA=1500 pixeles.
  - Distancia frontal aproximada (cm): X=35250/altura_del_cono_en_pixeles.
  - Exposicion inicial automatica; manual de respaldo -5, brillo 81.
  - Camara invertida: rotacion de 180 grados por defecto.
  - Perfil original por defecto; tolerante disponible con I.
  - V4: dimensiones reales (23.5 x 14 cm; punta 2.5 cm; espesor base 1 mm).
  - V5: tolerancia geometrica moderada para el cono fisico; color y pareja intactos.
  - C* indica base recuperada a partir de un borde observado.
  - V6: ArUco ORIGINAL ID 1, lado negro 10 cm, pose IPPE_SQUARE aproximada.
  - V9: fusion independiente, rescate por bordes observados y prioridad cercana.
  - V8: rescate auxiliar de naranja desaturado al sol; L activa/desactiva.
  - V7: coordenadas alineadas al chasis, origen provisional en la lente:
    X adelante, Y derecha, Z arriba; yaw correctivo positivo antihorario.
    IMPORTANTE: los campos x_cm/y_cm/z_cm de JSON cambian de significado
    respecto a V6. No conectar consumidores antiguos sin actualizarlos.

Instalar: py -m pip install opencv-contrib-python numpy
Ejecutar: py vision_MT9005_C270_v9_1_robusto.py

Teclas (con foco en ventana de video):
    Q o ESC : salir
    M       : mostrar/ocultar mascara
    I       : alternar fusion AUTO / original / tolerante / iPad brillante
    F       : invertir imagen 180 grados
    J / K   : bajar / subir brillo
    H       : alternar altura real 23.5 / patron iPad 18 cm
    C       : activar/desactivar CLAHE auxiliar
    P       : propiedades nativas de camara (Windows)
    S       : guardar captura original y vista previa anotada
    A       : alternar exposicion automatica / manual
    [ y ]   : cambiar exposicion manual -1 / +1

L alterna rescate solar; R reinicia seguimiento; S guarda tambien JSON; D muestra/oculta candidatos rechazados.
Validacion geometrica estricta: los umbrales son iniciales, no entrenados.
No mueve el robot ni envia comandos a Teensy. Los ejes tienen los sentidos del
chasis, con origen provisional en el centro optico. Falta medir extrinsecos.
X es profundidad frontal, Y lateral (derecha positiva), Z vertical (arriba).
Yaw es una correccion, no un angulo absoluto: positivo a la izquierda.
El error longitudinal de estacionamiento ArUco queda sin definir (None) hasta
integrar sensores y establecer la distancia final segura.
Las estimaciones NO compensan distorsion ni inclinacion de la camara y requieren
validacion con conos reales al montar la webcam sobre el robot.
"""

from __future__ import annotations

import os
import math
import time
import json
import argparse
import struct
from i2c_compat import SMBus, i2c_msg
from collections import deque
from control_robusto import lateral
from functools import lru_cache
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np


# ------------------------ CONFIGURACION -------------------------
CAMARA = 0
CAPTURA_ANCHO = 1280
CAPTURA_ALTO = 720
CAPTURA_FPS = 15
VIDEO_ANCHO = 640
VIDEO_ALTO = 360
ALTURA_CONO_CM = 23.5
ALTURA_PATRON_IPAD_CM = 18.0
ALTURA_REAL_CM = 23.5
ANCHO_BASE_REAL_CM = 14.0
ANCHO_PUNTA_REAL_CM = 2.5
ESPESOR_BASE_REAL_CM = 0.1
# Margenes provisionales para perspectiva, segmentacion y base no medida en diagonal.
RECUPERACION_BASE = True
CAMARA_INVERTIDA = True
CLAHE_INICIAL = True
SOLAR_ACTIVO = True  # recuperacion auxiliar, no sustituye HSV normal
PERFIL_INICIAL = "fusion"
CLAHE = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
FOCAL_EFECTIVA_PX = 1500.0  # focal de trabajo unificada (aprox.)
FOCAL_X_PX = 1500.0  # aprox. fx=fy; no hay calibracion intrinseca completa

# Valores medidos en la ultima prueba de la C270 en Windows.
EXPOSICION_AUTOMATICA_INICIAL=False
EXPOSICION_MANUAL=-8
BRILLO_CAMARA=3
GANANCIA=1  #0.3

HSV_ORIGINAL={"H min": 0, "H max": 22, "S min": 85,
              "S max": 255, "V min": 80, "V max": 255}

# Perfil temporal para imagen naranja sobre una pantalla (NO sustituye el HSV original).
HSV_IPAD_MIN = np.array([0, 25, 90], dtype=np.uint8)
HSV_IPAD_MAX = np.array([42, 255, 255], dtype=np.uint8)

ARUCO_DICCIONARIO = cv2.aruco.DICT_ARUCO_ORIGINAL if hasattr(cv2, "aruco") else None
ARUCO_ID_OBJETIVO = 1
ARUCO_LADO_CM = 10.0
ARUCO_ERROR_MAX_PX = 3.0  # provisional, no garantiza exactitud metrica
ARUCO_LADO_MIN_PX = 25.0
ARUCO_FRAMES_ESTABLES = 5
ARUCO_TIEMPO_ESTABLE_S = 0.25
# Pose aproximada: focal efectiva de conos; sin calibracion de distorsion.
NOMBRE_VIDEO = "MT9005 | V10 - Fusion optimizada"
NOMBRE_MASCARA = "MT9005 | Mascara naranja"
NOMBRE_HSV = "MT9005 | Ajustes HSV original"
COLOR_NARANJA = (0, 180, 255)
COLOR_VERDE = (40, 220, 70)
COLOR_MAGENTA = (230, 45, 235)
COLOR_AZUL = (255, 180, 0)

# Umbrales iniciales de prueba, no tolerancias de seguridad del robot.
SEPARACION_MIN_CM = 30.0
SEPARACION_MAX_CM = 85.0  # centros de conos, no ancho libre de paso
TOL_LATERAL_CM = 2.0
TOL_YAW_DEG = 1.0
DIST_PRECRUCE_CM = 10. 
AVANCE_MIN_VISUAL_CM = 8.0
FRAMES_ESTABLES = 1
TIEMPO_ESTABLE_S = 0.01
FRAMES_ALINEADOS = 1
TIEMPO_PERDIDA_S = 3
N_CHECKPOINTS = 5

# Filtros de forma iniciales (adimensionales, independientes de la distancia).
# Evaluados sobre la silueta completa; calibrar con conos fisicos sin relajar
# el filtro solo para conseguir una deteccion positiva.
FORMA_MIN_H_PX = 30
FORMA_ASPECTO = (0.85, 3.2)   # altura / ancho total (incluida base)
FORMA_SOLIDEZ_MIN = 0.78
FORMA_OCUPACION = (0.35, 0.83)
FORMA_COBERTURA_MIN = 0.78  # mascara original dentro de silueta rellena
FORMA_NARANJA_FUERTE_MIN = 0.45
FORMA_NARANJA_FUERTE_IPAD_MIN = 0.20
FORMA_SIMETRIA_MAX = 0.13  # desvio de eje respecto al ancho total
FORMA_AJUSTE_MAX = 0.10    # residuo de ajuste de anchos / ancho total
FORMA_INVERSION_MAX = 0.08 # estrechamiento local tolerado / ancho total
FORMA_ENSANCHAMIENTO_MIN = 0.22
FORMA_BASE_MIN = 0.80
FORMA_RELACION_PUNTA_MAX = 0.65
FORMA_PUNTA_ABSOLUTA_MAX = 0.34
# V5: margenes exclusivos del cono fisico; no se relaja el perfil iPad.
REAL_ANCHO_ALTO = (0.38, 0.90)
REAL_SOLIDEZ_MIN = 0.72
REAL_PUNTA_ABSOLUTA_MAX = 0.45
REAL_RELACION_PUNTA_MAX = 0.73
REAL_AJUSTE_MAX = 0.12
REAL_SIMETRIA_MAX = 0.16
REAL_ERROR_MEDIANA_MAX = 0.10
REAL_ERROR_PERFIL_MAX = 0.17
PAREJA_AMBIGUEDAD = 0.12
PAREJA_NIVEL_BASE_CM = 8.0 # mas margen proporcional a la separacion



#para coms
TEENSY_ADDR = 101
I2C_BUS = 1
LIN_SCALE = 1      # must match the Teensy
ANG_SCALE = 100    # Teensy: thetadot = Datos[2] / 100.0f;
LIMITE_MM_S = 450
SUMA_LW = 125

KP_LAT = 0.75      # (mm/s) per cm
KP_W = 0.25       # (rad/s) per rad
V_MAX = 100        # mm/s
W_MAX = 0.4        # rad/s
TOL_E_CM = 1.0
TOL_GIRO_DEG = 0.5
LIM_RUMBO_DEG = 5 # keeps the gate in view
YAW_OFFSET_DEG = 0.0
CAM_OFFSET_X_CM = 15.0  # camera distance ahead of robot center
SIGNO_VY = -1       # 1 if +vy moves left
SIGNO_W = 1        # 1 if +omega turns counterclockwise

KP_AV = 3.5           # (mm/s) per cm
DIST_FINAL_CM = 10   # stop this far from the gate
V_LAT_MIN = 25       # mm/s, los motores no se mueven mas lento
V_BUSQ_LAT = 25      # mm/s lateral al perder la puerta lejos
BANDA_AVANCE_CM = 100  # advance only when this close to the center line

PERFIL_INICIAL = "original"
SOLAR_ACTIVO = False

#cono solo lejos
DIST_CONO_SOLO_CM = 125
TOL_CONO_DEG = 3
KP_CONO = 0.3
W_CONO_MIN = 0.20      # rad/s, raise if the motors don't move
W_CONO_MAX = 0.25
FRAMES_CONO_SOLO = 3   # consecutive frames before turning

#cono solo cerca
DIST_CONO_CERCA_CM = 100
W_BUSQUEDA = 0.12        # very slow turn, rad/s
GIRO_MAX_S = 15          # give up after this long
FRAMES_CERCA = 3
FRAMES_SIN_VER = 2       # fotogramas sin ver conos antes de invertir el giro
DIST_MAX_CONO_CM = 300    # conos mas lejos que esto se ignoran
ANCHO_PUERTA_CM = 50     # MEASURE: distance between cone centers
DIST_ENTRADA_CM = 120    # gate lost closer than this -> use orange blobs
DISPARO_CM = 70          # umbral nominal (main.py lo configura a 65)
DISPARO_ANTICIPADO_CM = 80.0  # iniciar antes de perder geometria, solo centrado

def umbral_cruce_cm():
    return max(DISPARO_CM, DISPARO_ANTICIPADO_CM)

AREA_MIN_NARANJA = 400   # px, at half resolution
SEP_MIN_PX = 200         # px, at full resolution
V_NARANJA = 60           # mm/s
V_CIEGO = 80             # mm/s
AVANCE_CIEGO_CM = 55

@lru_cache(maxsize=24)
def kernel_elipse(k):
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(k,k))


def abrir_camara(indice: int):
    """Solicita HD y conserva el objeto VideoCapture abierto."""
    if os.name == "nt":
        cap = cv2.VideoCapture(indice, cv2.CAP_DSHOW)
        if not cap.isOpened():
            cap.release()
            cap = cv2.VideoCapture(indice)
    else:
        cap = cv2.VideoCapture(indice, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(f"No se pudo abrir la camara {indice}; proba 0, 1 o 2.")

    # MJPG suele permitir 1280x720 en la C270 con ancho de banda USB normal.
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAPTURA_ANCHO)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAPTURA_ALTO)
    cap.set(cv2.CAP_PROP_FPS, CAPTURA_FPS)
    print("Camara abierta; resolucion reportada:",
          int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), "x",
          int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    return cap


def fijar_exposicion(cap, auto: bool, valor_manual: int, brillo: int, verbose=True):
    """Configura parametros de DirectShow; el driver puede ignorar set()."""
    if os.name == "nt":
        cambios = [(cv2.CAP_PROP_AUTO_EXPOSURE, 0.75 if auto else 0.25, "autoexp")]
        if not auto:
            cambios.append((cv2.CAP_PROP_EXPOSURE, float(valor_manual), "exposicion"))
        cambios.append((cv2.CAP_PROP_BRIGHTNESS, float(brillo), "brillo"))
    else:
        # V4L2/UVC: modo 3 (aperture priority/auto), 1 (manual).
        # Exposicion absoluta en unidades de 100 us; conversion aproximada
        # de la escala log2(seconds) de DirectShow. Depende del backend.
        try:
            backend = cap.getBackendName()
        except (cv2.error, AttributeError):
            backend = "desconocido"
        if backend != "V4L2":
            print("Controles de camara no configurados para backend", backend)
            return
        cambios = [(cv2.CAP_PROP_AUTO_EXPOSURE, 3 if auto else 1, "autoexp V4L2")]
        if not auto:
            cambios.append((cv2.CAP_PROP_EXPOSURE, max(1,round(10000*2**valor_manual)), "exposicion V4L2"))
        # OpenCV/V4L2 puede normalizar brillo a 0..1. No asumir que 81
        # equivale al mismo valor fisico que en Windows.
        cambios.append((cv2.CAP_PROP_BRIGHTNESS, brillo/255.0, "brillo V4L2 (normalizado)"))

    for propiedad, valor, nombre in cambios:
        try:
            aceptado = cap.set(propiedad, valor)
            leido = cap.get(propiedad)
            if verbose:
                print(f"{nombre}: pedido={valor:g} / leido={leido:g} / "
                      f"aceptado={aceptado} (verificar visualmente)")
        except cv2.error as exc:
            print(f"Control {nombre} no disponible: {exc}")


def iniciar_controles_hsv():
    cv2.namedWindow(NOMBRE_HSV, cv2.WINDOW_NORMAL)
    for clave, valor in HSV_ORIGINAL.items():
        limite = 179 if clave.startswith("H") else 255
        cv2.createTrackbar(clave, NOMBRE_HSV, valor, limite, lambda _v: None)
    cv2.resizeWindow(NOMBRE_HSV, 340, 310)


def obtener_hsv_original():
    try:
        v = {clave: cv2.getTrackbarPos(clave, NOMBRE_HSV) for clave in HSV_ORIGINAL}
    except cv2.error:
        v = HSV_ORIGINAL
    inferior = np.array([min(v["H min"], v["H max"]),
                         min(v["S min"], v["S max"]),
                         min(v["V min"], v["V max"])], dtype=np.uint8)
    superior = np.array([max(v["H min"], v["H max"]),
                         max(v["S min"], v["S max"]),
                         max(v["V min"], v["V max"])], dtype=np.uint8)
    return inferior, superior


def validar_forma_cono(contorno, mascara_cruda, hsv, modo_ipad=False,
                       tolerante=False, mascara_semilla=None, solar=False):
    """Clasificacion determinista; no devuelve una probabilidad estadistica.

    Examina una ROI por candidato, no repite operaciones sobre todo el frame.
    Perfil de anchura medido en 7 franjas del cuerpo, mas la zona de la base.
    """
    x, y, w, h = cv2.boundingRect(contorno)
    area = cv2.contourArea(contorno)
    aspecto = h / max(w, 1)
    metricas = {"aspecto": float(aspecto)}
    if h < FORMA_MIN_H_PX or w < 12:
        return False, "muy pequeno", metricas
    real = ALTURA_CONO_CM == ALTURA_REAL_CM
    metricas["ancho_alto"] = float(w / h)
    if real and not REAL_ANCHO_ALTO[0] <= w / h <= REAL_ANCHO_ALTO[1]:
        return False, "ancho/alto real", metricas
    if not FORMA_ASPECTO[0] <= aspecto <= FORMA_ASPECTO[1]:
        return False, "proporcion", metricas
    hull_area = cv2.contourArea(cv2.convexHull(contorno))
    solidez = area / max(hull_area, 1.)
    ocupacion = area / max(w*h, 1.)
    metricas.update(solidez=solidez, ocupacion=ocupacion)
    if solidez < (REAL_SOLIDEZ_MIN if real else FORMA_SOLIDEZ_MIN):
        return False, "contorno irregular", metricas
    if not FORMA_OCUPACION[0] <= ocupacion <= FORMA_OCUPACION[1]:
        return False, "ocupacion", metricas

    silueta = np.zeros((h, w), dtype=np.uint8)
    local = contorno - np.array([[[x, y]]], dtype=contorno.dtype)
    cv2.drawContours(silueta, [local], -1, 255, cv2.FILLED)
    dentro = silueta != 0
    n = int(np.count_nonzero(dentro))
    cruda = mascara_cruda[y:y+h, x:x+w] != 0
    cobertura = np.count_nonzero(dentro & cruda) / max(1, n)
    roi = hsv[y:y+h, x:x+w]
    # Naranja intenso como evidencia adicional; el HSV editable sigue intacto.
    fuerte = ((roi[:,:,0] <= 25) & (roi[:,:,1] >= 155) & (roi[:,:,2] >= 95))
    fraccion_fuerte = np.count_nonzero(dentro & fuerte) / max(1, n)
    metricas.update(cobertura=float(cobertura), naranja_fuerte=float(fraccion_fuerte))
    if solar:
        # El sol diluye la saturacion. Exigir cromaticidad residual, luz alta
        # y evidencia de naranja en la mitad inferior; no aceptar blanco puro.
        hue, sat, val = (roi[:,:,i] for i in range(3))
        naranja = (hue <= 25) & (sat >= 85) & (val >= 165)
        naranja_total = np.count_nonzero(dentro & naranja)/max(1,n)
        inferior = np.indices((h,w))[0] >= int(.55*h)
        n_inf = np.count_nonzero(dentro & inferior)
        naranja_inf = np.count_nonzero(dentro & inferior & naranja)/max(1,n_inf)
        med_v = float(np.median(val[dentro]))
        metricas.update(solar=True,naranja_residual=float(naranja_total),
                        naranja_residual_inferior=float(naranja_inf), mediana_v=med_v)
        if med_v < 180 or naranja_total < .15 or naranja_inf < .22:
            return False, "solar: evidencia naranja insuficiente", metricas
    elif tolerante:
        semilla = mascara_semilla[y:y+h, x:x+w] != 0
        fraccion_semilla = np.count_nonzero(dentro & semilla) / max(1, n)
        metricas["fraccion_semilla"] = float(fraccion_semilla)
        if fraccion_semilla < 0.30:
            return False, "poca evidencia naranja", metricas
    if cobertura < (0.70 if tolerante else FORMA_COBERTURA_MIN):
        return False, "color discontinuo", metricas
    if not solar and fraccion_fuerte < (0.24 if tolerante else FORMA_NARANJA_FUERTE_IPAD_MIN if modo_ipad else FORMA_NARANJA_FUERTE_MIN):
        return False, "naranja debil", metricas

    # Solo filas de la silueta rellena, excluyendo la punta redondeada extrema.
    # Argmax vectorizado evita bucles por pixel.
    presente = dentro.any(axis=1)
    iz = np.argmax(dentro, axis=1)
    de = w - 1 - np.argmax(dentro[:, ::-1], axis=1)
    anchos = np.where(presente, de-iz+1, 0)
    ejes = (iz + de) / 2.0
    niveles = np.array([.12,.23,.34,.45,.56,.67,.78])
    def banda(v, t, delta=.035):
        a, b = max(0, int((t-delta)*h)), min(h, max(1, int((t+delta)*h)+1))
        return float(np.median(v[a:b]))
    perfil = np.array([banda(anchos,t)/w for t in niveles])
    centros = np.array([banda(ejes,t)/w for t in niveles])
    base = max(banda(anchos,t)/w for t in (.85,.90,.94,.97))
    # Ajuste lineal de anchos del cuerpo: cono = ensanchamiento progresivo.
    pendiente, intercepto = np.polyfit(niveles, perfil, 1)
    residuo = float(np.max(np.abs(perfil-(pendiente*niveles+intercepto))))
    simetria = float(np.max(np.abs(centros - 0.5)))
    met = {"perfil_ancho": perfil.tolist(), "base_rel":float(base),
           "residuo_ancho":residuo, "simetria":simetria,
           "ensanchamiento":float(perfil[-1]-perfil[0])}
    metricas.update(met)
    punta_max = REAL_PUNTA_ABSOLUTA_MAX if real else FORMA_PUNTA_ABSOLUTA_MAX
    relacion_max = REAL_RELACION_PUNTA_MAX if real else FORMA_RELACION_PUNTA_MAX
    if perfil[0] > punta_max or perfil[0] > relacion_max * max(perfil[-1], .01):
        return False, "punta demasiado ancha", metricas
    if perfil[-1]-perfil[0] < FORMA_ENSANCHAMIENTO_MIN or np.min(np.diff(perfil)) < -FORMA_INVERSION_MAX:
        return False, "no ensancha", metricas
    if residuo > (REAL_AJUSTE_MAX if real else FORMA_AJUSTE_MAX):
        return False, "perfil irregular", metricas
    if simetria > (0.20 if solar and real else REAL_SIMETRIA_MAX if real else FORMA_SIMETRIA_MAX):
        return False, "asimetria", metricas
    if real:
        # Cono fisico: base 14 cm, punta 2.5 cm, espesor 1 mm.
        # No se exige una pestana visible: a 1m mide ~1.5 px de espesor.
        esperado = (ANCHO_PUNTA_REAL_CM + (ANCHO_BASE_REAL_CM-ANCHO_PUNTA_REAL_CM)*niveles)/ALTURA_REAL_CM
        desv = np.abs(perfil*w/h - esperado)
        metricas["error_perfil_real"] = float(np.max(desv))
        metricas["error_mediano_perfil_real"] = float(np.median(desv))
        if np.median(desv) > REAL_ERROR_MEDIANA_MAX or np.max(desv) > REAL_ERROR_PERFIL_MAX:
            return False, "perfil no coincide cono real", metricas
        if not REAL_ANCHO_ALTO[0] <= base*w/h <= REAL_ANCHO_ALTO[1] or base < perfil[-1]-.05:
            return False, "base real incompatible", metricas
    elif base < FORMA_BASE_MIN or base < perfil[-1] + .035:
        return False, "base no definida", metricas
    return True, "forma valida", metricas


def recuperar_base_cono(contorno, mascara, frame):
    """Separa una region unida al suelo SOLO con evidencia de borde inferior.

    No estima altura a partir de una punta sola, ni extrapola conos recortados.
    El ajuste lineal se usa para delimitar el cuerpo, no para inventar pixeles.
    Devuelve contorno recuperado y diagnostico, o None si es ambiguo.
    """
    x,y,w,h = cv2.boundingRect(contorno)
    H,W = frame.shape[:2]
    if h < 45 or w < 18 or y <= 2 or w/h > 3.0:
        return None, {}
    # Una sola componente, incluso si la superficie ocupa casi todo el ancho.
    sil = np.zeros((h,w),np.uint8)
    cv2.drawContours(sil,[contorno-np.array([[[x,y]]],dtype=contorno.dtype)],-1,255,cv2.FILLED)
    present = sil.any(axis=1)
    l = np.argmax(sil!=0,axis=1).astype(float)
    r = (w-1-np.argmax(sil[:,::-1]!=0,axis=1)).astype(float)
    widths = r-l+1
    # Buscar transiciones horizontales REALES en la imagen de color.
    # Diferencia vertical sobre dos filas suavizadas: tolera ruido y reflejos.
    roi = frame[y:y+h,x:x+w].astype(np.float32)
    suave = cv2.GaussianBlur(roi,(3,3),0)
    grad = np.max(np.abs(suave[2:]-suave[:-2]),axis=2)
    candidatos=[]
    # Altura posible inferior al contorno unido; preservar minimo de forma.
    niveles=np.array([.12,.23,.34,.45,.56,.67,.78])
    esperado=(ANCHO_PUNTA_REAL_CM+(ANCHO_BASE_REAL_CM-ANCHO_PUNTA_REAL_CM)*niveles)/ALTURA_REAL_CM
    alturas=np.arange(max(40,int(h*.22)),h-3,2,dtype=int)
    alturas=alturas[(y+alturas<H-4)&(alturas>=FORMA_MIN_H_PX)]
    filas_todas=np.minimum(h-1,np.round(alturas[:,None]*niveles).astype(int))
    wi_todos=widths[filas_todas]/alturas[:,None]
    desv=np.abs(wi_todos-esperado)
    plausibles=present[filas_todas].all(axis=1)&(np.max(desv,axis=1)<=.11)&(np.median(desv,axis=1)<=.060)
    for n,filas,wi in zip(alturas[plausibles],filas_todas[plausibles],wi_todos[plausibles]):
        pl=np.polyfit(filas,l[filas],1); pr=np.polyfit(filas,r[filas],1)
        if not (-.48 <= pl[0] <= -.09 and .09 <= pr[0] <= .48): continue
        if max(np.max(np.abs(np.polyval(pl,filas)-l[filas])),np.max(np.abs(np.polyval(pr,filas)-r[filas])))>.055*n:
            continue
        a,b=float(np.polyval(pl,n)),float(np.polyval(pr,n))
        if not .44*n <= b-a+1 <= .76*n: continue
        if x+a<=3 or x+b>=W-4: continue
        # Superficie conectada: debe ensancharse fuera del cuerpo o continuar
        # de forma anormal bajo la base. No recuperar solo por una sombra.
        despues=widths[n:min(h,n+max(4,int(.08*n)))]
        if len(despues)<3: continue
        if np.max(despues)<(b-a)*1.12 and np.median(despues)>(b-a)*1.05: continue
        aa=max(0,int(a+.16*(b-a))); bb=min(w,int(b-.16*(b-a))+1)
        if bb-aa<8: continue
        # Borde que atraviesa la zona central de la base, no solo un brillo local.
        g=grad[max(0,n-3):min(len(grad),n+2),aa:bb]
        if not g.size: continue
        soporte=np.mean(g>=14,axis=1); med=np.median(g,axis=1)
        k=int(np.argmax(med+15*soporte))
        if soporte[k]<.62 or med[k]<16: continue
        fin=max(0,n-3)+k+1 # grad[i] centrado en fila i+1
        error=float(np.mean(np.abs(wi-esperado)))
        puntuacion=float(med[k]+15*soporte[k]-180*error)
        candidatos.append((puntuacion,fin,pl,pr,float(soporte[k]),float(med[k])))
    if not candidatos: return None,{}
    candidatos.sort(key=lambda c:c[0],reverse=True)
    score,fin,pl,pr,soporte,contraste=candidatos[0]
    # Dos bordes inferiores plausibles muy separados: no decidir por fuerza.
    if any(abs(c[1]-fin)>max(6,.065*fin) and c[0]>=score-5 for c in candidatos[1:]):
        return None, {"recuperacion":"base ambigua"}
    if y+fin>=H-3 or fin<FORMA_MIN_H_PX: return None,{}
    # Conservar solo pixeles observados dentro del cuerpo, limitando la madera.
    rec=np.zeros_like(sil)
    margen=max(2,int(.025*fin))
    for j in range(fin+1):
        a=max(0,int(math.floor(np.polyval(pl,j)))-margen)
        b=min(w,int(math.ceil(np.polyval(pr,j)))+margen+1)
        if j<.10*fin: # punta: no recortar redondeo real
            a=max(0,int(l[j])); b=min(w,int(r[j])+1)
        if b>a: rec[j,a:b]=mascara[y+j,x+a:x+b]
    cs,_=cv2.findContours(rec,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    if not cs: return None,{}
    c=max(cs,key=cv2.contourArea)+np.array([[[x,y]]],dtype=contorno.dtype)
    xx,yy,ww,hh=cv2.boundingRect(c)
    if abs(yy-y)>2 or abs(hh-fin)>max(4,.04*fin) or xx<=2 or yy<=2 or xx+ww>=W-2 or yy+hh>=H-2:
        return None,{}
    return c,{"recuperacion":"borde inferior observado", "soporte_borde":soporte,"contraste_borde":contraste,"alto_original_px":h}


def detectar_conos_perfil(frame, inferior, superior, modo_ipad=False, diagnostico=None,
                   tolerante=True, clahe=True, *, hsv=None, semilla=None):
    """Segmentacion auxiliar limitada por evidencia de naranja y forma completa.

    CLAHE solo auxilia al canal V. No cambia el frame original ni H/S.
    Los huecos interiores se contabilizan en cobertura: no se acepta una
    silueta inventada sin evidencia suficiente de color.
    """
    if hsv is None: hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    if semilla is None: semilla = cv2.inRange(hsv, inferior, superior)
    tolerante = tolerante and not modo_ipad
    if modo_ipad:
        mascara_cruda = cv2.inRange(hsv, HSV_IPAD_MIN, HSV_IPAD_MAX)
        b, g, r = cv2.split(frame)
        dominancia = ((r.astype(np.int16) - b.astype(np.int16) >= 28) &
                      (r.astype(np.int16) >= g.astype(np.int16) - 12))
        mascara_cruda = cv2.bitwise_and(mascara_cruda, dominancia.astype(np.uint8)*255)
    elif tolerante:
        h, sat, v = cv2.split(hsv)
        h_ok = (h >= inferior[0]) & (h <= superior[0])
        s_ok = (sat >= min(int(inferior[1]), 65)) & (sat <= superior[1])
        v_ok = (v >= min(int(inferior[2]), 45))
        if clahe:
            v_aux = CLAHE.apply(v)
            v_ok |= (v >= 25) & (v_aux >= 65)
        debil = h_ok & s_ok & v_ok & (v <= superior[2])
        mascara_cruda = cv2.bitwise_or(semilla, debil.astype(np.uint8)*255)
    else:
        mascara_cruda = semilla.copy()
    kernel = kernel_elipse(5)
    mascara = cv2.morphologyEx(mascara_cruda, cv2.MORPH_OPEN, kernel)
    k = 11 if modo_ipad else 7 if tolerante else 5
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_CLOSE,
                               kernel_elipse(k))
    # Cierre local proporcional: une interrupciones pequenas, nunca usa un
    # casco convexo para fabricar un cono. Limite de 21px a 720p.
    if tolerante:
        iniciales, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        alto_f, ancho_f = frame.shape[:2]
        recuperada = mascara.copy()
        for c in iniciales:
            x,y,w,h = cv2.boundingRect(c)
            if h < 25 or cv2.contourArea(c) < 140:
                continue
            k = min(21, max(3, int(h*.045)//2*2+1))
            pad = k+2
            x0,y0 = max(0,x-pad), max(0,y-pad)
            x1,y1 = min(ancho_f,x+w+pad), min(alto_f,y+h+pad)
            roi = mascara[y0:y1,x0:x1]
            cierre = cv2.morphologyEx(roi, cv2.MORPH_CLOSE,
                         kernel_elipse(k))
            recuperada[y0:y1,x0:x1] |= cierre
        mascara = recuperada
    contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    conos = []
    alto_f, ancho_f = frame.shape[:2]
    for contorno in contornos:
        area = cv2.contourArea(contorno)
        if area < 250:
            continue
        x, y, w, h = cv2.boundingRect(contorno)
        completo = (x > 2 and y > 2 and x+w < ancho_f-2 and y+h < alto_f-2)
        c = {"x": x, "y": y, "w": w, "h": h, "cx": x+w/2,
             "cy": y+h/2, "base_y": y+h, "area": area, "completo": completo}
        valido, motivo, met = validar_forma_cono(contorno, mascara_cruda, hsv, modo_ipad, tolerante, semilla) if completo else (False,"recortado",{})
        if not valido and RECUPERACION_BASE and ALTURA_CONO_CM == ALTURA_REAL_CM and not modo_ipad:
            recuperado, info = recuperar_base_cono(contorno, mascara, frame)
            if recuperado is not None:
                ok, causa, met2 = validar_forma_cono(recuperado, mascara_cruda, hsv, modo_ipad, tolerante, semilla)
                if ok:
                    contorno = recuperado
                    x,y,w,h = cv2.boundingRect(contorno)
                    c.update(x=x,y=y,w=w,h=h,cx=x+w/2,cy=y+h/2,base_y=y+h,
                             area=cv2.contourArea(contorno),completo=True,recuperado=True)
                    valido,motivo,met = True,"base recuperada",dict(met2,**info)
                else:
                    met.update(info, motivo_recuperacion=causa)
            elif info:
                met.update(info)
        c.update(forma_valida=valido, motivo=motivo, metricas_forma=met)
        if diagnostico is not None:
            diagnostico.append(c)
        if valido:
            conos.append(c)
            # Rellenar solo el interior de contornos ya validados (diagnostico).
            cv2.drawContours(mascara, [contorno], -1, 255, cv2.FILLED)
    conos.sort(key=lambda c: c["area"], reverse=True)
    return conos, mascara



def detectar_conos_sol(frame, hsv, conos, mascara, diagnostico, semillas_extra=None):
    """Rescate de conos lavados por luz fuerte, sin alterar el perfil interior.

    Varios niveles cromaticos. Se usa la geometria completa observada, no se
    extrapola la punta ni se rellena un casco convexo sin evidencia.
    """
    H,S,V = (hsv[:,:,i] for i in range(3))
    if np.count_nonzero(V >= 200) < .015*V.size:
        return
    B,G,R = (frame[:,:,i].astype(np.int16) for i in range(3))
    # Hue naranja a amarillo-naranja y contraste R/B: evita suelo blanco.
    cromatico = (H <= 32) & (V >= 165) & (R-B >= 30) & (R-G >= 6)
    Hf,Wf = V.shape
    candidatos = []
    # Las ultimas pasadas recuperan amarillo palido (H hasta 39) solo si
    # conserva evidencia naranja en el conjunto y zona inferior del cono.
    amarillo_sol = (H <= 39) & (V >= 175) & (R-B >= 24) & (R-G >= -15)
    for smin, base_color, cierre in ((75,cromatico,7),(55,cromatico,7),
                                    (35,cromatico,7),(35,amarillo_sol,7),(35,amarillo_sol,11)):
        raw = (base_color & (S >= smin)).astype(np.uint8)*255
        m = cv2.morphologyEx(raw,cv2.MORPH_OPEN,
                            kernel_elipse(5))
        m = cv2.morphologyEx(m,cv2.MORPH_CLOSE,
                            kernel_elipse(cierre))
        contornos,_ = cv2.findContours(m,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        for c in contornos:
            x,y,w,h = cv2.boundingRect(c)
            area = cv2.contourArea(c)
            if area < 250 or h < FORMA_MIN_H_PX or not (x>2 and y>2 and x+w<Wf-2 and y+h<Hf-2):
                continue
            # Misma forma real que V7; solo la prueba de color es distinta.
            ok,causa,met = validar_forma_cono(c,raw,hsv,solar=True)
            if not ok:
                if semillas_extra is not None and h>=30 and .16<=w/h<=1.7:
                    semillas_extra.append(dict(x=x,y=y,w=w,h=h,cx=x+w/2,cy=y+h/2,base_y=y+h,area=area,completo=True,forma_valida=False,motivo=causa,metricas_forma=met))
                continue
            # Seleccion por coincidencia geometrica, no por saturacion maxima.
            calidad = met['error_mediano_perfil_real'] + .5*met['error_perfil_real'] + .3*(1-met['solidez']) + .15*(1-met['cobertura'])
            d = dict(x=x,y=y,w=w,h=h,cx=x+w/2,cy=y+h/2,base_y=y+h,area=area,
                     completo=True,forma_valida=True,motivo='forma valida solar',
                     metricas_forma=dict(met,saturacion_min_solar=smin,cierre_solar_px=cierre),solar=True)
            candidatos.append((calidad,d,c))
    def solapa(a,b):
        iw=max(0,min(a['x']+a['w'],b['x']+b['w'])-max(a['x'],b['x']))
        ih=max(0,min(a['y']+a['h'],b['y']+b['h'])-max(a['y'],b['y']))
        return iw*ih >= .40*min(a['w']*a['h'],b['w']*b['h'])
    for _,d,c in sorted(candidatos,key=lambda t:t[0]):
        if any(solapa(d,a) for a in conos):
            continue
        conos.append(d)
        cv2.drawContours(mascara,[c],-1,255,cv2.FILLED)
        if diagnostico is not None:
            diagnostico.append(d)


# V9: geometric fallback, only on ROIs with chromatic evidence.
def solapados(a,b):
    iw=max(0,min(a['x']+a['w'],b['x']+b['w'])-max(a['x'],b['x']))
    ih=max(0,min(a['y']+a['h'],b['y']+b['h'])-max(a['y'],b['y']))
    # Overlapping boxes of two different cones can occur in perspective.
    return iw*ih >= .45*min(a['w']*a['h'],b['w']*b['h']) and abs(a['cx']-b['cx']) < .55*max(a['w'],b['w'])


def recuperar_trapecio(frame, hsv, semilla, c):
    """Fit two observed oblique edges + observed top/base. No inferred height
    from a single side. Bright low saturation allowed only inside this ROI.
    """
    H,W=frame.shape[:2]; x,y,w,h=(c[k] for k in ('x','y','w','h'))
    if h<28 or w<8 or w>2.5*h: return None
    # ROI allows missing halves and reflection extending downwards.
    escala=max(h, int(w/.60)); pad=max(10,int(.48*escala))
    x0=max(0,x-pad); x1=min(W,x+w+pad)
    y0=max(0,y-int(.75*escala)); y1=min(H,y+h+int(.40*escala))
    if (x1-x0)*(y1-y0)>W*H*.72: return None
    roi=frame[y0:y1,x0:x1]; rh,rw=roi.shape[:2]
    sm=cv2.GaussianBlur(roi,(3,3),0)
    # Chromatic edges + luminance: even a washed-out side can have a boundary.
    gray=cv2.cvtColor(sm,cv2.COLOR_BGR2GRAY)
    r=sm[:,:,2]; b=sm[:,:,0]
    chroma=cv2.subtract(r,b)
    edges=cv2.bitwise_or(cv2.Canny(gray,35,85),cv2.Canny(chroma,20,55))
    lines=cv2.HoughLinesP(edges,1,np.pi/180,threshold=max(12,int(h*.17)),minLineLength=max(16,int(h*.32)),maxLineGap=max(4,int(h*.12)))
    if lines is None: return None
    # OpenCV bindings may return (N, 1, 4), (N, 4), or a single (4,) line.
    lines = np.asarray(lines)
    if lines.size == 0 or lines.size % 4 != 0:
        return None
    sides=[[],[]]
    for p in lines.reshape(-1, 4):
        a,b,d,e=map(float,p)
        if e<b: a,b,d,e=d,e,a,b
        if e-b<max(13,h*.28): continue
        m=(d-a)/(e-b)
        if not .08<=abs(m)<=.48: continue
        # Keep only lines near the chromatic proposal.
        mid=(a+d)/2+x0
        if mid<x-.55*escala or mid>x+w+.55*escala: continue
        sides[int(m>0)].append((m,a-m*b,b,e,e-b))
    for i in (0,1): sides[i]=sorted(sides[i],key=lambda q:-q[4])[:12]
    if not all(sides): return None
    dt=cv2.distanceTransform(255-edges,cv2.DIST_L2,3)
    # Horizontal edge evidence is independent of color. Use vertical derivative
    # rather than allowing any edge near the base (e.g. side or reflection).
    gy=np.max(np.abs(cv2.Sobel(sm,cv2.CV_32F,0,1,ksize=3)),axis=2)/4
    gy=cv2.dilate(gy,np.ones((3,1),np.uint8))
    hue,sat,val=(hsv[y0:y1,x0:x1,i] for i in range(3))
    seed=semilla[y0:y1,x0:x1]!=0
    rr,gg,bb=(roi[:,:,i].astype(np.int16) for i in (2,1,0))
    pale=(hue<=39)&(sat>=25)&(rr-bb>=23)&(rr-gg>=-13)&(val>=45)
    orange=(hue<=25)&(sat>=60)&(rr-bb>=25)&(rr-gg>=5)&(val>=40)
    best=[]
    def support(xs,ys,arr,threshold,less=False):
        xi=np.rint(xs).astype(int); yi=np.rint(ys).astype(int)
        if (xi<0).any() or (xi>=rw).any() or (yi<0).any() or (yi>=rh).any(): return 0.
        return float(np.mean(arr[yi,xi]<=threshold if less else arr[yi,xi]>=threshold))
    for ml,bl,tl,el,ll in sides[0]:
        for mr,br,tr,er,lr in sides[1]:
            slope=mr-ml
            if not .32<=slope<=.72 or abs(ml+mr)>.25: continue
            apex=(bl-br)/slope
            # top estimated from side endpoint and from expected tip/base ratio;
            # enumerate only plausible ranges then REQUIRE actual top/base edges.
            span=max(el,er)-min(tl,tr)
            if span<max(22,h*.38): continue
            # Each pair of side lines fixes horizontal edge samples at every row.
            # Vectorize the same 16 horizontal samples for all image rows.
            # No downsampling: identical pixel positions and thresholds.
            filas_borde=np.arange(rh,dtype=np.float64)
            le=ml*filas_borde+bl; ri=mr*filas_borde+br
            xi=np.rint(np.linspace(le+.14*(ri-le),ri-.14*(ri-le),16,axis=1)).astype(np.int32)
            validas=(ri-le>=5)&(xi>=0).all(axis=1)&(xi<rw).all(axis=1)
            valores=gy[np.arange(rh)[:,None],np.clip(xi,0,rw-1)]
            soporte_punta=np.where(validas,np.mean(valores>=12,axis=1),0.)
            soporte_base=np.where(validas,np.mean(valores>=15,axis=1),0.)
            def borde(yy,tip,ht):
                inicio=max(3,round(yy)-max(2,int(.035*ht)))
                fin=min(rh-3,round(yy)+max(3,int(.035*ht))+1)
                if fin<=inicio: return 0.,yy
                arr=(soporte_punta if tip else soporte_base)[inicio:fin]
                k=int(np.argmax(arr)); ss=float(arr[k])
                return (ss,inicio+k) if ss>0 else (0.,yy)
            evaluados=set()
            for ht in sorted(set(round(v) for v in (span*.85,span,span*1.12,span*1.25,span*1.42,h*.65,h*.85,h,h*1.2,h*1.45,h*1.75))):
                if ht<30 or ht>min(600,rh-4): continue
                if min(ll,lr)<.36*ht: continue
                for top in (apex+.106*ht/slope, min(tl,tr)-.035*ht, max(tl,tr)-.025*ht, y-y0):
                    top=float(top)
                    if top<3 or top+ht>=rh-3 or abs(top+ y0-y)>.75*escala: continue
                    wt=slope*(top-apex); wb=wt+slope*ht
                    if not .045<=wt/ht<=.19 or not .40<=wb/ht<=.83: continue
                    # Search actual top/base positions close to this hypothesis.
                    st,yt=borde(top,True,ht); sb,yb=borde(top+ht,False,ht)
                    if st<.44 or sb<.56 or yb-yt<30: continue
                    # The remaining tests depend only on this pair and the
                    # observed top/base rows, not the original hypothesis.
                    if (yt,yb) in evaluados: continue
                    evaluados.add((yt,yb))
                    hh=yb-yt; l0=ml*yt+bl; r0=mr*yt+br; l1=ml*yb+bl; r1=mr*yb+br
                    if not .035<=(r0-l0)/hh<=.21 or not .40<=(r1-l1)/hh<=.85: continue
                    if min(l0,l1)+x0<=3 or max(r0,r1)+x0>=W-4 or yt+y0<=3 or yb+y0>=H-4: continue
                    ys=np.linspace(yt+.10*hh,yb-.08*hh,36); tol=max(2.1,min(4.,hh*.018))
                    sl=support(ml*ys+bl,ys,dt,tol,True); sr=support(mr*ys+br,ys,dt,tol,True)
                    if min(sl,sr)<.60 or (sl+sr)/2<.73: continue
                    # Color sampled throughout the interior. A pale side may be
                    # white, but cannot fabricate both sides without orange.
                    ys2=np.linspace(yt+.10*hh,yb-.06*hh,18)
                    fs=np.linspace(.10,.90,13)
                    ly=ml*ys2+bl; ry=mr*ys2+br
                    xx=np.rint(ly[:,None]+(ry-ly)[:,None]*fs).astype(int); yy=np.broadcast_to(np.rint(ys2).astype(int)[:,None],xx.shape)
                    if (xx<0).any() or (xx>=rw).any(): continue
                    pc=float(pale[yy,xx].mean()); oc=float(orange[yy,xx].mean()); sc=float(seed[yy,xx].mean())
                    if pc<.37 or oc<.18 or sc<.08 or (hh<55 and sc<.25): continue
                    if orange[yy[-6:],xx[-6:]].mean()<.15 or np.count_nonzero(pale[yy,xx].mean(axis=1)>.20)<14: continue
                    # A recovered cone must explain the proposal, not an unrelated edge.
                    cx=(l1+r1)/2+x0; by=yb+y0; tx=yt+y0
                    if not x-.35*hh<=cx<=x+w+.35*hh or min(by,y+h)-max(tx,y)<.42*min(h,hh): continue
                    score=.25*sl+.25*sr+.16*sb+.09*st+.15*pc+.10*oc - .15*abs((r1-l1)/hh-.596)
                    best.append((score,(l0,r0,l1,r1,yt,yb),dict(bordes_izq=sl,bordes_der=sr,borde_base=sb,borde_punta=st,color_palido=pc,naranja_residual=oc,semilla=sc)))
    if not best: return None
    best.sort(key=lambda q:-q[0]); score,(l0,r0,l1,r1,yt,yb),met=best[0]
    # Reject alternatives with comparable evidence but substantially different height.
    if any(abs(q[1][5]-yb)>max(7,.12*(yb-yt)) and abs(q[1][4]-yt)<.15*(yb-yt) and q[0]>score-.018 for q in best[1:]): return None
    poly=np.round([[l0+x0,yt+y0],[r0+x0,yt+y0],[r1+x0,yb+y0],[l1+x0,yb+y0]]).astype(np.int32).reshape(-1,1,2)
    xx,yy,ww,hh=cv2.boundingRect(poly)
    d=dict(x=xx,y=yy,w=ww,h=hh,cx=float((l1+r1)/2+x0),cy=yy+hh/2,base_y=yy+hh,area=cv2.contourArea(poly),completo=True,forma_valida=True,motivo='bordes observados',recuperado=True,fuente='geometria',metricas_forma=dict(met,calidad=score))
    return d,poly


def detectar_conos(frame, inferior, superior, modo_ipad=False, diagnostico=None,
                   tolerante=True, clahe=True, fusion=True):
    # Each mask is independent: original detections are never erased by noise
    # introduced by the other masks. Manual modes remain useful for diagnosis.
    hsv=cv2.cvtColor(frame,cv2.COLOR_BGR2HSV)
    semilla=cv2.inRange(hsv,inferior,superior)
    d0=[]
    conos, mascara=detectar_conos_perfil(frame,inferior,superior,modo_ipad,d0,
                                        tolerante and not fusion,clahe,hsv=hsv,semilla=semilla)
    for c in conos: c['fuente']='ipad' if modo_ipad else 'tolerante' if tolerante and not fusion else 'original'
    if modo_ipad or ALTURA_CONO_CM != ALTURA_REAL_CM:
        if diagnostico is not None: diagnostico.extend(d0)
        return conos,mascara
    extra=[]; dsol=[]
    if SOLAR_ACTIVO:
        detectar_conos_sol(frame,hsv,conos,mascara,dsol,extra)
        for c in dsol: c['fuente']='solar'
    d1=[]
    if fusion:
        aux, m=detectar_conos_perfil(frame,inferior,superior,False,d1,True,clahe,hsv=hsv,semilla=semilla)
        for c in aux:
            c['fuente']='tolerante'
            if not any(solapados(c,k) for k in conos):
                conos.append(c)
                # diagnostic mask only for accepted auxiliary ROI
                x,y,w,h=(c[k] for k in ('x','y','w','h'))
                mascara[y:y+h,x:x+w] |= m[y:y+h,x:x+w]
    # Only try geometric rescue for meaningful chromatic proposals, largest first.
    # Preserve an already validated cone; do not replace its measurement
    # with a geometric guess. Search only missing cones.
    proposals=[]
    for c in sorted(d0+d1+extra,key=lambda c:-c['h']):
        if c['forma_valida'] or c['h']<30 or c['w']<9 or not .13<=c['w']/c['h']<=2.4: continue
        if any(solapados(c,k) for k in conos): continue
        if any(solapados(c,k) for k in proposals): continue
        proposals.append(c)
    # Bound the number of expensive geometric ROIs per frame.
    for c in proposals[:6] if fusion else []:
        res=recuperar_trapecio(frame,hsv,semilla,c)
        if res is None: continue
        k,poly=res
        if any(solapados(k,a) for a in conos): continue
        conos.append(k)
        cv2.drawContours(mascara,[poly],-1,255,cv2.FILLED)
    # Keep likely incomplete cones as a veto for selecting a far checkpoint.
    # Conservative: their dimensions are not published as metric observations.
    for c in proposals:
        if any(solapados(c,k) for k in conos): continue
        if c['h']>=48 and .15<=c['w']/c['h']<=1.15 and c['motivo'] in ('asimetria','contorno irregular','punta demasiado ancha','naranja debil','poca evidencia naranja','recortado','perfil irregular','perfil no coincide cono real','base real incompatible','solar: evidencia naranja insuficiente','ancho/alto real'):
            x,y,w,h=(c[k] for k in ('x','y','w','h'))
            reg=hsv[y:y+h,x:x+w]
            q=(reg[:,:,0]<=39)&(reg[:,:,1]>=35)&(reg[:,:,2]>=45)
            if q.size and q.mean()>=.16:
                widths=q.sum(axis=1)
                a=float(np.median(widths[int(.10*h):int(.23*h)+1]))
                b=float(np.median(widths[int(.39*h):int(.57*h)+1]))
                # require some evidence of taper, not just a tall orange object.
                if b>=max(4.,1.22*a) and a>=1.:
                    c['posible_cono_incompleto']=True
    conos.sort(key=lambda c:-c['area'])
    if diagnostico is not None:
        diagnostico.extend(conos)
        rech=[]
        for c in sorted(d0+d1+extra,key=lambda c:(not c.get('posible_cono_incompleto',False),-c['area'])):
            if c['forma_valida'] or any(solapados(c,a) for a in conos+rech): continue
            rech.append(c)
        diagnostico.extend(rech)
    return conos,mascara


def elegir_pareja(conos, ancho, alto, hd_ok, referencia=None, candidatos=None, distancia_esperada_cm=None):
    """Pareja completa, geometria plausible y continuidad temporal.
    La identidad global del checkpoint corresponde al mapa, no a la camara.
    """
    opciones = []
    for i, a in enumerate(conos):
        for b in conos[i+1:]:
            if not all(c.get("forma_valida",False) and c["completo"] for c in (a,b)):
                continue
            if abs(a["cx"] - b["cx"]) < 35:
                continue
            hmax = max(a["h"], b["h"])
            if min(a["h"], b["h"]) / hmax < 0.45:
                continue
            pareja = sorted((a,b), key=lambda c:c["cx"])
            g = centro_puerta(pareja, ancho, alto, hd_ok)
            if g is None or not SEPARACION_MIN_CM <= g["separacion_cm"] <= SEPARACION_MAX_CM:
                continue
            if g["separacion_centros_cm"] <= 0:
                continue
            # Coherencia aproximada de bases: margen amplio por inclinacion
            # desconocida de la camara. No equivale a comprobar plano del suelo.
            desnivel = abs(g["izq"]["z_cm"]-g["der"]["z_cm"])
            if desnivel > PAREJA_NIVEL_BASE_CM + .25*g["separacion_cm"]:
                continue
            if distancia_esperada_cm is not None and abs(g['x_cm']-distancia_esperada_cm)>max(35.,.25*distancia_esperada_cm):
                continue
            # Do not skip the nearest visible cone to select a farther gate.
            if any(k is not a and k is not b and k['h']>1.45*max(a['h'],b['h']) for k in conos):
                continue
            if any(k.get('posible_cono_incompleto') and k['h']>1.65*max(a['h'],b['h']) for k in (candidatos or [])):
                continue
            punt = (abs(a["cy"]-b["cy"]) + abs(a["h"]-b["h"])) / hmax
            if referencia is not None:
                dist = max(abs(g[k]["u"]-referencia[k]["u"]) for k in ("izq","der"))
                salto_x = abs(g["x_cm"]-referencia["x_cm"])
                if dist > max(100., 0.12*ancho) or salto_x > max(25.,0.30*referencia["x_cm"]):
                    continue
                punt += 3.0*dist/ancho + salto_x/max(1.,referencia["x_cm"])
            opciones.append((punt, pareja,g["x_cm"]))
    if opciones and referencia is None:
        cerca=min(o[2] for o in opciones)
        opciones=[o for o in opciones if o[2]<=cerca+max(25.,.20*cerca)]
    opciones.sort(key=lambda item:item[0])
    if not opciones or (len(opciones)>1 and opciones[1][0]-opciones[0][0]<PAREJA_AMBIGUEDAD):
        return None
    return opciones[0][1]


def coordenadas_robot_desde_camara(xc, yc, zc):
    """Permutacion de ejes, origen lente; NO aplica extrinsecos de montaje."""
    return float(zc), float(xc), float(-yc)


def estimar_cono(cono, ancho_captura, alto_captura, valido_hd=True):
    """Posicion aproximada de la base: X adelante, Y derecha, Z arriba."""
    if not valido_hd or not cono.get("forma_valida",False) or not cono["completo"] or cono["h"] <= 0:
        return None
    xc = (cono["cx"] - ancho_captura / 2.0) * ALTURA_CONO_CM / cono["h"] * FOCAL_EFECTIVA_PX / FOCAL_X_PX
    zc = FOCAL_EFECTIVA_PX * ALTURA_CONO_CM / cono["h"]
    yc = (cono["base_y"] - alto_captura / 2.0) * zc / FOCAL_EFECTIVA_PX
    x, y, z = coordenadas_robot_desde_camara(xc, yc, zc)
    return {"x_cm": x, "y_cm": y, "z_cm": z,
            "u": cono["cx"], "v": cono["base_y"], "h_px": cono["h"]}


def centro_puerta(pareja, ancho, alto, valido_hd=True):
    """Punto medio 3D de las bases en ejes del robot, origen lente."""
    if pareja is None:
        return None
    izq, der = sorted(pareja, key=lambda c: c["cx"])
    pi = estimar_cono(izq, ancho, alto, valido_hd)
    pd = estimar_cono(der, ancho, alto, valido_hd)
    if pi is None or pd is None:
        return None
    x, y, z = [(pi[k] + pd[k]) / 2.0 for k in ("x_cm", "y_cm", "z_cm")]
    dx = pd["x_cm"] - pi["x_cm"]
    dy = pd["y_cm"] - pi["y_cm"]
    u = ancho / 2.0 + FOCAL_X_PX * y / x
    v = alto / 2.0 - FOCAL_EFECTIVA_PX * z / x
    # Si el cono derecho tiene mayor X, el robot debe girar a la izquierda.
    yaw = math.degrees(math.atan2(dx, dy))
    return {"izq": pi, "der": pd, "x_cm": x, "y_cm": y, "z_cm": z,
            "u": u, "v": v, "error_normalizado": (u - ancho / 2.0) / (ancho / 2.0),
            "separacion_centros_cm": dy, "separacion_cm": math.hypot(dx, dy),
            "yaw_deg": yaw}


def errores_visuales(medida, objetivo):
    """Salida unificada; errores geometricos, NO velocidades ni permiso de avanzar.
    e_x_cm para conos = profundidad hasta centro de puerta, no cruce completo.
    Para ArUco no hay error longitudinal de estacionamiento hasta definir sensores.
    e_y_cm se refiere a los ejes ACTUALES; recalcular despues de cada giro.
    """
    if medida is None:
        return None
    return {"e_x_cm": medida["x_cm"] if objetivo == "conos" else None,
            "e_y_cm": medida["y_cm"], "e_theta_deg": medida["yaw_deg"],
            "e_theta_rad": (math.radians(medida["yaw_deg"])
                            if medida["yaw_deg"] is not None else None),
            "distancia_frontal_cm": medida["x_cm"],
            "origen": "lente; montaje extrinseco pendiente",
            "objetivo": objetivo, "solo_visual": True}



class SeguimientoCheckpoint:
    """Observador visual. No controla motores ni incrementa el mapa sin odometria.

    La confirmacion externa exige avance normal firmado DESDE el instante de
    anclaje y distancia desde la camara hasta el extremo posterior del robot.
    El llamador debe validar identidad por mapa, pose, odometria y seguridad.
    """
    def __init__(self, checkpoint=1):
        self.checkpoint = checkpoint
        self.reiniciar()

    def reiniciar(self):
        self.referencia = None
        self.hist = deque(maxlen=3)
        self.inicio = None
        self.ultima = None
        self.x_inicial = None
        self.alineados = 0
        self.ancla = None
        self.estado = "BUSCAR" if self.checkpoint <= N_CHECKPOINTS else "FINALIZADO"
        self.filtrado = None

    def actualizar(self, g, ahora):
        if self.estado in ("ESPERAR_ODOM", "FINALIZADO"):
            return
        if g is None:
            # Una perdida corta no equivale a cruce ni autoriza movimiento.
            self.filtrado = None
            self.hist.clear()
            self.inicio = None
            self.alineados = 0
            if self.ultima is not None and ahora-self.ultima >= TIEMPO_PERDIDA_S:
                if self.ancla is not None:
                    self.estado = "ESPERAR_ODOM"
                else:
                    self.reiniciar()
                    self.estado="SIN_PAREJA"
            else:
                self.estado = "BUSCAR" if self.referencia is None else "SIN_PAREJA"
            return
        if self.ultima is not None and ahora-self.ultima >= TIEMPO_PERDIDA_S:
            if self.ancla is not None:
                self.estado = "ESPERAR_ODOM"
                self.filtrado = None
                return
            ref=self.referencia
            self.reiniciar()
            self.referencia=ref
        self.referencia = g
        self.ultima = ahora
        if self.inicio is None:
            self.inicio = ahora
            self.ancla = None  # al recuperar, exigir precruce nuevamente
        self.hist.append(g)
        if len(self.hist) < FRAMES_ESTABLES or ahora-self.inicio < TIEMPO_ESTABLE_S:
            self.estado = "ESTABILIZAR"
            self.filtrado = None
            return
        f = {k: float(np.median([m[k] for m in self.hist]))
             for k in ("x_cm", "y_cm", "z_cm", "yaw_deg", "separacion_cm")}
        f["avance_visual_cm"] = 0. if self.x_inicial is None else self.x_inicial-f["x_cm"]
        self.filtrado = f
        if self.x_inicial is None:
            self.x_inicial = f["x_cm"]
        alineado = abs(f["y_cm"]) <= TOL_LATERAL_CM and abs(f["yaw_deg"]) <= TOL_YAW_DEG
        self.alineados = self.alineados+1 if alineado else 0
        # La distancia normal al plano de la puerta desde la camara.
        theta = math.radians(f["yaw_deg"])
        d_normal = f["x_cm"]*math.cos(theta) - f["y_cm"]*math.sin(theta)
        if not alineado:
            self.estado = "ALINEAR"
            self.ancla = None
        elif self.alineados >= FRAMES_ALINEADOS and 0 < d_normal <= DIST_PRECRUCE_CM and f["avance_visual_cm"] >= AVANCE_MIN_VISUAL_CM:
            self.estado = "PRECRUCE"
            # Ancla cada vez que hay una observacion fiable. Un integrador debe
            # guardar la pose odometrica del mismo instante (t monotonic).
            self.ancla = {"t": ahora, "distancia_normal_cm": d_normal,
                          "x_cm": f["x_cm"], "y_cm": f["y_cm"], "yaw_deg": f["yaw_deg"]}
        else:
            self.estado = "APROXIMAR"
            self.ancla = None

    def confirmar_cruce(self, avance_normal_cm, posterior_cam_cm, margen_cm,
                        mapa_ok=False, odometria_ok=False, ancla_t=None):
        """API para futura navegacion: no se invoca automaticamente desde video.
        avance_normal_cm: desplazamiento de la CAMARA hacia el otro lado del plano
        fijo de la puerta, proyectado en su normal desde el ancla. No longitud
        de trayectoria. posterior_cam_cm: distancia camara a extremo posterior
        del chasis proyectada sobre la normal en la orientacion de cruce.
        """
        if self.estado != "ESPERAR_ODOM" or self.ancla is None:
            return False
        if not (mapa_ok and odometria_ok and ancla_t == self.ancla["t"]):
            return False
        vals = (avance_normal_cm, posterior_cam_cm, margen_cm)
        if not all(math.isfinite(v) and v >= 0 for v in vals):
            return False
        if avance_normal_cm < self.ancla["distancia_normal_cm"] + posterior_cam_cm + margen_cm:
            return False
        self.checkpoint += 1
        self.reiniciar()
        return True

    def resumen(self):
        return {"checkpoint": self.checkpoint, "estado": self.estado,
                "medida_filtrada": self.filtrado, "ancla": self.ancla,
                "errores_visuales": errores_visuales(self.filtrado, "conos"),
                "modo": "solo visual, sin motores ni odometria conectada"}



def crear_detector_aruco():
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("Falta cv2.aruco")

    ar = cv2.aruco

    # Compatibilidad con OpenCV 4.6 de Raspberry Pi
    if hasattr(ar, "Dictionary_get"):
        dicc = ar.Dictionary_get(ARUCO_DICCIONARIO)
        parametros = ar.DetectorParameters_create()
        detector = None
    else:
        dicc = ar.getPredefinedDictionary(ARUCO_DICCIONARIO)
        parametros = ar.DetectorParameters()
        detector = None

    parametros.cornerRefinementMethod = ar.CORNER_REFINE_SUBPIX
    parametros.adaptiveThreshWinSizeMin = 3
    parametros.adaptiveThreshWinSizeMax = 53
    parametros.adaptiveThreshWinSizeStep = 10
    parametros.minMarkerPerimeterRate = 0.02

    if not hasattr(ar, "Dictionary_get"):
        detector = ar.ArucoDetector(dicc, parametros)

    return detector, dicc, parametros



def detectar_aruco(frame, detector, diccionario, parametros):
    gris = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if detector is not None:
        esquinas, ids_brutos, rechazados = detector.detectMarkers(gris)
    else:
        esquinas, ids_brutos, rechazados = cv2.aruco.detectMarkers(
            gris, diccionario, parameters=parametros)
    ids = np.asarray(ids_brutos).reshape(-1).astype(int).tolist() if ids_brutos is not None else []
    # Imagen grande nativa: no duplicamos su tamaño para evitar costo adicional.
    return esquinas, ids, rechazados


def estimar_pose_aruco(esquinas, ancho, alto):
    """Pose de marcador cuadrado en cm, ejes robot con origen en lente.
    X adelante, Y derecha, Z arriba; yaw correctivo positivo hacia izquierda.
    No produce comandos ni fija distancia final de estacionamiento.
    """
    if (ancho, alto) != (CAPTURA_ANCHO, CAPTURA_ALTO):
        return None
    p = np.ascontiguousarray(esquinas, dtype=np.float64).reshape(4, 2)
    if not np.isfinite(p).all() or np.any(p < 2) or np.any(p[:, 0] >= ancho-2) or np.any(p[:, 1] >= alto-2):
        return None
    lados = np.linalg.norm(np.roll(p, -1, axis=0)-p, axis=1)
    if min(lados) < ARUCO_LADO_MIN_PX or not cv2.isContourConvex(p.astype(np.float32)):
        return None
    a = ARUCO_LADO_CM / 2
    obj = np.array([[-a,a,0],[a,a,0],[a,-a,0],[-a,-a,0]], dtype=np.float64)
    K = np.array([[FOCAL_X_PX,0,ancho/2],[0,FOCAL_EFECTIVA_PX,alto/2],[0,0,1]],dtype=np.float64)
    dist = np.zeros((5,1), dtype=np.float64)
    try:
        _, rs, ts, *_ = cv2.solvePnPGeneric(obj,p,K,dist,flags=cv2.SOLVEPNP_IPPE_SQUARE)
    except cv2.error:
        rs, ts = [], []
    # ITERATIVE aporta una alternativa cuando IPPE es numericamente degenerado.
    candidatos = [(r,t,"IPPE") for r,t in zip(rs,ts)]
    try:
        ok,r,t=cv2.solvePnP(obj,p,K,dist,flags=cv2.SOLVEPNP_ITERATIVE)
        if ok:
            candidatos.append((r,t,"ITERATIVE"))
    except cv2.error:
        pass
    opciones = []
    for r,t,metodo in candidatos:
        if not (np.isfinite(r).all() and np.isfinite(t).all()):
            continue
        R,_ = cv2.Rodrigues(r)
        t=t.reshape(3)
        n=R[:,2]  # normal exterior del marcador, hacia la camara
        if np.min((obj @ R.T + t)[:,2]) <= 0 or np.dot(n,t)>=0:
            continue
        q,_=cv2.projectPoints(obj,r,t,K,dist)
        err=float(np.sqrt(np.mean(np.sum((q.reshape(4,2)-p)**2,axis=1))))
        yaw=math.degrees(math.atan2(float(n[0]),float(-n[2])))
        x, y, z = coordenadas_robot_desde_camara(*t)
        opciones.append(dict(x_cm=x,y_cm=y,z_cm=z,
                            distancia_cm=float(np.linalg.norm(t)),
                            distancia_plano_cm=float(-np.dot(n,t)),yaw_deg=yaw,
                            error_reproyeccion_px=err,normal_robot=list(coordenadas_robot_desde_camara(*n)),
                            normal_camara_opencv=n.tolist(),
                            lado_min_px=float(min(lados)),metodo=metodo))
    if not opciones:
        return None
    opciones.sort(key=lambda x:x['error_reproyeccion_px'])
    mejor=opciones[0]
    if mejor['error_reproyeccion_px'] > ARUCO_ERROR_MAX_PX:
        return None
    # IPPE puede producir dos poses casi indistinguibles: no publicar un yaw
    # fiable si la reproyeccion no distingue orientaciones discrepantes.
    ambiguo=any(o['error_reproyeccion_px']-mejor['error_reproyeccion_px']<0.5
                and abs(o['yaw_deg']-mejor['yaw_deg'])>5 for o in opciones[1:])
    mejor['yaw_ambiguo']=bool(ambiguo)
    if ambiguo:
        mejor['yaw_deg']=None
    return mejor


class SeguimientoArUco:
    def __init__(self):
        self.reiniciar()

    def reiniciar(self):
        self.muestras=deque(maxlen=ARUCO_FRAMES_ESTABLES)
        self.inicio=None
        self.ultima=None

    def actualizar(self, pose, ahora):
        if pose is None:
            self.reiniciar()
            return None
        if self.ultima is not None:
            anterior=self.muestras[-1]
            if (ahora-self.ultima>0.5 or abs(pose['x_cm']-anterior['x_cm'])>max(15,anterior['x_cm']*.25)
                    or abs(pose['y_cm']-anterior['y_cm'])>max(10,anterior['x_cm']*.12)):
                self.reiniciar()
        if self.inicio is None:
            self.inicio=ahora
        self.muestras.append(pose)
        self.ultima=ahora
        if len(self.muestras)<ARUCO_FRAMES_ESTABLES or ahora-self.inicio<ARUCO_TIEMPO_ESTABLE_S:
            return None
        datos={k:float(np.median([m[k] for m in self.muestras])) for k in
               ('x_cm','y_cm','z_cm','distancia_cm','distancia_plano_cm','error_reproyeccion_px')}
        yaws=[m['yaw_deg'] for m in self.muestras]
        datos['yaw_deg']=float(np.median(yaws)) if all(y is not None for y in yaws) and max(yaws)-min(yaws)<=10 else None
        return datos


def texto(imagen, mensaje, x, y, color=(255, 255, 255), escala=0.52, grosor=1):
    cv2.putText(imagen, mensaje, (int(x), int(y)), cv2.FONT_HERSHEY_SIMPLEX,
                escala, (10, 10, 10), grosor + 2, cv2.LINE_AA)
    cv2.putText(imagen, mensaje, (int(x), int(y)), cv2.FONT_HERSHEY_SIMPLEX,
                escala, color, grosor, cv2.LINE_AA)


def punto_preview(x, y, sx, sy):
    return int(round(x * sx)), int(round(y * sy))


def procesar_frame(frame, detector, diccionario, parametros, hsv_inf, hsv_sup,
                    modo_ipad=False, seguimiento=None, ver_rechazados=False,
                    tolerante=True, clahe=True, seguimiento_aruco=None, fusion=True, *, analizar_aruco=True, dibujar=True):
    """Analiza una captura y retorna imagen compacta, mascara y datos."""
    t_proceso=time.perf_counter()
    alto, ancho = frame.shape[:2]
    hd_ok = (ancho, alto) == (CAPTURA_ANCHO, CAPTURA_ALTO)
    diagnostico = []    
    conos, mascara = detectar_conos(frame, hsv_inf, hsv_sup, modo_ipad, diagnostico, tolerante, clahe, fusion)
    conos = [c for c in conos
             if (m := estimar_cono(c, ancho, alto, hd_ok)) is None
             or m["x_cm"] <= DIST_MAX_CONO_CM]
    pareja = elegir_pareja(conos, ancho, alto, hd_ok,
                           seguimiento.referencia if seguimiento else None, candidatos=diagnostico)
    centro_candidato = centro_puerta(pareja, ancho, alto, hd_ok)
    if seguimiento is not None:
        seguimiento.actualizar(centro_candidato, time.monotonic())
    # Sin confirmacion temporal no se dibuja ni publica un centro de paso.
    validada = bool(centro_candidato and seguimiento is not None and seguimiento.filtrado is not None
                    and seguimiento.estado in ("ALINEAR","APROXIMAR","PRECRUCE"))
    centro = centro_candidato if validada else None
    pareja = pareja if validada else None
    esquinas, ids, rechazados = detectar_aruco(frame, detector, diccionario, parametros) if analizar_aruco else ([], [], [])

    objetivos = [pts for pts, ident in zip(esquinas, ids) if ident == ARUCO_ID_OBJETIVO]
    pose_aruco = estimar_pose_aruco(objetivos[0], ancho, alto) if len(objetivos)==1 else None
    pose_estable = seguimiento_aruco.actualizar(pose_aruco, time.monotonic()) if seguimiento_aruco is not None else None
    # Solo diagnostico durante el recorrido; el mapa debe confirmar C5.
    habilitado_mapa = bool(seguimiento and seguimiento.checkpoint > N_CHECKPOINTS)
    
    if not dibujar:
        ms = (time.perf_counter() - t_proceso) * 1000
        #print("ARUCO dbg:", analizar_aruco, "ids=", list(ids), "pose=", pose_aruco is not None,
        #     "estable=", pose_estable is not None)
        return None, None, {"procesamiento_ms": ms, "n_conos": len(conos),
                            "hay_pareja": centro_candidato is not None,
                            "conos": conos,
                            "aruco": {"pose_instantanea": pose_aruco,
                                      "pose_estable": pose_estable}}
    
    escala = min(1., VIDEO_ANCHO / ancho, VIDEO_ALTO / alto)
    wv, hv = max(1, round(ancho * escala)), max(1, round(alto * escala))
    if escala < 1.:
        vista = cv2.resize(frame, (wv, hv), interpolation=cv2.INTER_AREA)
        mascara_vista = cv2.resize(mascara, (wv, hv), interpolation=cv2.INTER_NEAREST)
    else:
        vista = frame.copy()
        mascara_vista = mascara.copy()
    sx, sy = wv / ancho, hv / alto
    cv2.line(vista, (wv // 2, 0), (wv // 2, hv - 1), COLOR_AZUL, 1)

    # Diagnostico opcional: rojo = candidato HSV rechazado por forma/color.
    if ver_rechazados:
        for c in diagnostico:
            if c["forma_valida"]:
                continue
            a = punto_preview(c["x"],c["y"],sx,sy)
            b = punto_preview(c["x"]+c["w"],c["y"]+c["h"],sx,sy)
            cv2.rectangle(vista,a,b,(0,0,255),1)
            texto(vista,c["motivo"],max(4,min(a[0],wv-155)),max(12,a[1]-5),(80,80,255),.42)

    # Conos, bases y profundidad individual (sobre la vista compacta).
    for i, cono in enumerate(conos, 1):
        x, y, w, h = cono["x"], cono["y"], cono["w"], cono["h"]
        a = punto_preview(x, y, sx, sy)
        b = punto_preview(x + w, y + h, sx, sy)
        cv2.rectangle(vista, a, b, COLOR_VERDE if cono["completo"] else (0, 0, 255), 2)
        base = punto_preview(cono["cx"], cono["base_y"], sx, sy)
        cv2.circle(vista, base, 3, COLOR_VERDE, -1)
        medida = estimar_cono(cono, ancho, alto, hd_ok)
        if medida:
            etiqueta = f"C{i}{'G' if cono.get('fuente')=='geometria' else 'S' if cono.get('solar') else 'T' if cono.get('fuente')=='tolerante' else '*' if cono.get('recuperado') else ''}: X {medida['x_cm']:.0f}cm / {h}px"
        else:
            etiqueta = f"C{i}: sin X ({h}px)"
        etiqueta_x = max(4, min(a[0], wv - 155))
        etiqueta_y = max(12, a[1] - 7)
        texto(vista, etiqueta, etiqueta_x, etiqueta_y, COLOR_VERDE, escala=0.45)

    # ArUco: detectado a 1280x720, SOLO se reescala para dibujar.
    for pts in rechazados[:20] if not ids and ver_rechazados else []:
        poly = (np.asarray(pts, dtype=np.float32).reshape(-1, 2) * [sx, sy])
        cv2.polylines(vista, [np.round(poly).astype(np.int32)], True, (0, 255, 255), 1)
    for pts, ident in zip(esquinas, ids):
        p = np.asarray(pts, dtype=np.float32).reshape(4, 2) * [sx, sy]
        cv2.polylines(vista, [np.round(p).astype(np.int32)], True, COLOR_VERDE, 2)
        px, py = p.mean(axis=0)
        texto(vista, f"ArUco ID {ident}", max(4, int(px) - 38),
              max(12, int(py) - 9), COLOR_VERDE, escala=0.47)

    # Centro fisico del marcador proyectado: interseccion de diagonales.
    # Usar la pose valida si existe, sin confundirlo con el centro de la imagen.
    if pose_aruco is not None:
        u = ancho/2 + FOCAL_X_PX * pose_aruco["y_cm"] / pose_aruco["x_cm"]
        v = alto/2 - FOCAL_EFECTIVA_PX * pose_aruco["z_cm"] / pose_aruco["x_cm"]
        cv2.circle(vista, punto_preview(u,v,sx,sy), 5, COLOR_VERDE, -1)

    # Panel superior discreto.
    # Panel de estado separado: no oculta parte del video.
    perfil = "iPad" if modo_ipad else "Fusion AUTO" if fusion else "HSV tolerante" if tolerante else "HSV original"
    cabecera=np.full((50,wv,3),14,dtype=np.uint8)
    texto(cabecera, f"Conos: {len(conos)} | Rechazados: {len(diagnostico)-len(conos)} | {perfil} | {ancho}x{alto}",
          8, 19, (245, 245, 245), escala=0.46)
    estado = "ArUco en espera (fase de conos)" if not analizar_aruco else f"ArUco ID: {', '.join(map(str, ids))}" if ids else f"ArUco sin ID | candidatos: {len(rechazados)}"
    texto(cabecera, estado, 8, 40, COLOR_VERDE if ids else (0, 240, 255), escala=0.47)

    # Punto de cruce: punto medio geometrico aproximado entre las BASES.
    if pareja is not None:
        izq, der = pareja
        p1 = punto_preview(izq["cx"], izq["base_y"], sx, sy)
        p2 = punto_preview(der["cx"], der["base_y"], sx, sy)
        cv2.line(vista, p1, p2, COLOR_MAGENTA, 2)
        if centro:
            pc = punto_preview(centro["u"], centro["v"], sx, sy)
            cv2.circle(vista, pc, 6, COLOR_MAGENTA, -1)
            cv2.circle(vista, pc, 8, (255, 255, 255), 1)

    # Panel independiente debajo de la imagen: no oculta los conos.
    panel = np.full((116, wv, 3), (20,20,24), dtype=np.uint8)
    if not hd_ok:
        texto(panel, "Captura distinta de 1280x720: distancias deshabilitadas", 8, 20, COLOR_NARANJA, .44)
    elif centro:
        texto(panel, f"X puerta ~{centro['x_cm']:.1f} cm | centros ~{centro['separacion_cm']:.1f} cm",
              8, 20, COLOR_MAGENTA, .48)
    elif centro_candidato and seguimiento and seguimiento.estado == "ESTABILIZAR":
        texto(panel, "Pareja candidata: esperando estabilidad", 8, 20, COLOR_NARANJA, .46)
    else:
        texto(panel, "Sin pareja completa, estable y compatible", 8, 20, COLOR_NARANJA, .46)
    if seguimiento:
        r = seguimiento.resumen()
        texto(panel, f"C{r['checkpoint']} (referencia de prueba) | {r['estado']}", 8, 43,
              COLOR_VERDE if r['estado']=='PRECRUCE' else (255,255,255), .47)
        f = r['medida_filtrada']
        if f:
            lado = "DERECHA" if f['y_cm']>TOL_LATERAL_CM else ("IZQUIERDA" if f['y_cm']<-TOL_LATERAL_CM else "CENTRADO")
            giro = "IZQUIERDA" if f['yaw_deg']>TOL_YAW_DEG else ("DERECHA" if f['yaw_deg']<-TOL_YAW_DEG else "ALINEADO")
            texto(panel, f"Y lateral {f['y_cm']:+.1f}cm {lado} | Yaw Z {f['yaw_deg']:+.1f}deg {giro}",
                  8, 66, (230,230,230), .45)
            texto(panel, f"X filtrada {f['x_cm']:.1f}cm | acercamiento neto {f['avance_visual_cm']:+.1f}cm",
                  8, 87, (220,220,220), .44)
        elif r['estado']=='ESPERAR_ODOM':
            texto(panel, "No hay correccion visual. Esperando confirmacion odometrica.", 8, 66, COLOR_NARANJA, .43)
        else:
            texto(panel, "Sin correccion estable: esperar nueva pareja", 8, 66, COLOR_NARANJA, .45)
    texto(panel, "SOLO VISUAL", max(8,wv-100), 108, (180,210,210), .42)
    panel_ar = np.full((76,wv,3), (25,25,29),dtype=np.uint8)
    titulo = "ArUco ID 1 | 10 cm | " + ("FASE FINAL (mapa)" if habilitado_mapa else "PRUEBA VISUAL")
    texto(panel_ar,titulo,8,16,(200,220,255),.44)
    if pose_estable is not None:
        f = pose_estable
        texto(panel_ar,f"X {f['x_cm']:.1f}cm | Y {f['y_cm']:+.1f}cm {'DER' if f['y_cm']>TOL_LATERAL_CM else 'IZQ' if f['y_cm']<-TOL_LATERAL_CM else 'CENTRO'} | pared ~{f['distancia_plano_cm']:.1f}cm",8,34,COLOR_VERDE,.45)
        yaw = f['yaw_deg']
        msg = "Yaw ambiguo/inestable: no corregir giro" if yaw is None else f"Yaw Z {yaw:+.1f} deg | {'IZQUIERDA' if yaw>5 else 'DERECHA' if yaw<-5 else 'ALINEADO'}"
        texto(panel_ar,msg,8,52,COLOR_NARANJA if yaw is None else COLOR_VERDE,.44)
        texto(panel_ar,f"Reproy. {f['error_reproyeccion_px']:.2f}px | avance final: sensores pendientes",8,69,(200,200,200),.40)
    else:
        msg = "Estabilizando pose" if pose_aruco is not None else "Sin pose valida del ID 1"
        texto(panel_ar,msg,8,38,COLOR_NARANJA,.46)
    vista = np.vstack((cabecera,vista,panel,panel_ar))
    ms_proceso=(time.perf_counter()-t_proceso)*1000
    return vista, mascara_vista, {"version_datos": 7, "version_programa": 10, "procesamiento_ms":ms_proceso,
                                 "ejes": {"x":"adelante", "y":"derecha", "z":"arriba", "yaw_positivo":"antihorario visto desde arriba", "origen":"lente (extrinsecos pendientes)"},
                                 "conos": conos, "medidas_conos": [estimar_cono(c, ancho, alto, hd_ok) for c in conos], "pareja": pareja,
                                 "centro": centro, "pareja_visual_validada": validada,
                                 "candidatos_hsv": diagnostico, "aruco_ids": ids,
                                 "aruco": {"analizado":analizar_aruco,"id_objetivo":ARUCO_ID_OBJETIVO,"lado_cm":ARUCO_LADO_CM,
                                           "pose_instantanea":pose_aruco,"pose_estable":pose_estable,
                                           "fase_final_mapa":habilitado_mapa,"solo_visual":True,
                                           "errores_visuales":errores_visuales(pose_estable, "aruco")},
                                 "captura_hd": hd_ok, "altura_cono_cm": ALTURA_CONO_CM,
                                 "focal_px": FOCAL_EFECTIVA_PX, "perfil": perfil, "clahe": clahe, "rescate_solar": SOLAR_ACTIVO,
                                 "dimensiones_cono_real_cm": {"altura":ALTURA_REAL_CM,"base":ANCHO_BASE_REAL_CM,"punta":ANCHO_PUNTA_REAL_CM,"espesor_base":ESPESOR_BASE_REAL_CM},
                                 "seguimiento": seguimiento.resumen() if seguimiento else None}

def limit_velocity(vx, vy, omega):
    if not all(math.isfinite(v) for v in (vx, vy, omega)):
        raise ValueError("values must be finite numbers")
    worst = abs(vx) + abs(vy) + SUMA_LW * abs(omega)
    k = min(1.0, LIMITE_MM_S / worst) if worst else 1.0
    return vx * k, vy * k, omega * k


def pack_velocity(vx, vy, omega):
    return struct.pack(">hhh",
                       int(round(vx * LIN_SCALE, 6)),
                       int(round(vy * LIN_SCALE, 6)),
                       int(round(omega * ANG_SCALE, 6)))


def send_velocity(bus, vx, vy, omega):
    """Returns True on ACK."""
    frame = pack_velocity(*limit_velocity(vx, vy, omega))
    bus.i2c_rdwr(i2c_msg.write(TEENSY_ADDR, frame))
    time.sleep(0.02)
    reply = i2c_msg.read(TEENSY_ADDR, 1)
    bus.i2c_rdwr(reply)
    return list(reply)[0] == 1


def calcular_velocidad(f):
    if f is None:  # no stable gate: stop
        return 0.0, 0.0, 0.0
    psi = math.radians(f["yaw_deg"] - YAW_OFFSET_DEG)
    # Offset from the perpendicular line (+ = move right along the gate)
    e = (f["x_cm"] + CAM_OFFSET_X_CM) * math.sin(psi) + f["y_cm"] * math.cos(psi)
    # Turn toward perpendicular without losing sight of the gate
    rumbo = -math.atan2(f["y_cm"], f["x_cm"])
    lim = math.radians(LIM_RUMBO_DEG)
    giro = float(np.clip(psi, rumbo - lim, rumbo + lim))

    if abs(e) < TOL_E_CM:
        v = 0.0
    else:
        v = lateral(e, max_v=min(V_MAX, 50), dead_cm=TOL_E_CM, gain=4.0, min_v=V_LAT_MIN)
    
    if abs(giro) < math.radians(TOL_GIRO_DEG):
        w = 0.0
    else:   # nunca por debajo de W_CONO_MIN: los motores no giran mas lento
        w = math.copysign(min(W_MAX, max(0.0, abs(giro)-math.radians(TOL_GIRO_DEG))*0.9), giro)
    # Perpendicular distance to the gate
    d = (f["x_cm"] + CAM_OFFSET_X_CM) * math.cos(psi) - f["y_cm"] * math.sin(psi)
    u = 0.0
    banda = min(BANDA_AVANCE_CM, max(TOL_E_CM + 1, 0.35 * d - 25))
    if abs(e) < banda and abs(giro) < math.radians(3):
        u = float(np.clip(KP_AV * (d - DIST_FINAL_CM), 0, V_MAX))

    vx = v * math.sin(psi) + u * math.cos(psi)
    vy = -v * math.cos(psi) + u * math.sin(psi)
    return vx, SIGNO_VY * vy, SIGNO_W * w
    
_DIR = [0]      # sentido de giro fijado (+1 izquierda, -1 derecha)
_VISTO = [0.0]  # ultima vez que se vio el cono solo

def velocidad_cono_solo(conos, ancho, alto):
    """Gira hacia el lado donde esta el cono solo lejano y sigue girando."""
    if len(conos) == 1:
        hd = (ancho, alto) == (CAPTURA_ANCHO, CAPTURA_ALTO)
        m = estimar_cono(conos[0], ancho, alto, hd)
        if m is None or m["x_cm"] <= DIST_CONO_SOLO_CM:
            _DIR[0] = 0
            return None
        if _DIR[0] == 0:
            giro = -math.atan2(m["y_cm"], m["x_cm"] + CAM_OFFSET_X_CM)  # + = izquierda
            _DIR[0] = 1 if giro > 0 else -1
            print("solo: lado", _DIR[0], "| y_cm", round(m["y_cm"]), "| x_cm", round(m["x_cm"]))
        _VISTO[0] = time.monotonic()
    elif len(conos) == 0 and _DIR[0] != 0 and time.monotonic() - _VISTO[0] < 0.35:
        pass                            # cono fuera de vista: seguir girando
    else:
        _DIR[0] = 0                     # dos o mas conos, o se agoto el tiempo
        return None
    if len(conos) != 1:
        return None
    giro = -math.atan2(m["y_cm"], m["x_cm"] + CAM_OFFSET_X_CM)
    if abs(giro) <= math.radians(TOL_CONO_DEG):
        return None
    return 0.0, 0.0, SIGNO_W * max(-W_CONO_MAX, min(W_CONO_MAX, giro * 0.8))

def mascara_naranja_cerca(frame, inferior, superior):
    # Solo rescate de puerta: no modifica el detector geometrico original.
    chico = cv2.resize(frame, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(chico, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, inferior, superior)
    oscuro = cv2.inRange(hsv, (0, 140, 40), (22, 255, 255))
    rojo = cv2.inRange(hsv, (170, 140, 40), (179, 255, 255))
    m = cv2.bitwise_or(m, cv2.bitwise_or(oscuro, rojo))
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, kernel_elipse(5))


def centro_naranjas(frame, inferior, superior):
    """(distance_cm, lateral_cm) between the two largest orange blobs, or None."""
    m = mascara_naranja_cerca(frame, inferior, superior)
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cs = sorted((c for c in cs if cv2.contourArea(c) >= AREA_MIN_NARANJA),
                key=cv2.contourArea, reverse=True)
    xs = []
    for c in cs:
        x, _, w, _ = cv2.boundingRect(c)
        u = 2 * (x + w / 2)
        if not xs or abs(u - xs[0]) >= SEP_MIN_PX:
            xs.append(u)
        if len(xs) == 2:
            d = FOCAL_X_PX * ANCHO_PUERTA_CM / abs(xs[0] - xs[1])
            y = (sum(xs) / 2 - frame.shape[1] / 2) * d / FOCAL_X_PX
            return d, y
    return None


def hay_fragmento_naranja(frame, inferior, superior):
    """Evidence of a partial cone when two blobs can no longer be separated."""
    mascara = mascara_naranja_cerca(frame, inferior, superior)
    cs, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return any(cv2.contourArea(c) >= AREA_MIN_NARANJA for c in cs)


class Maniobra:
    def __init__(self):
        self.reiniciar()

    def reiniciar(self):
        self.modo = "NORMAL"
        self.cuenta = 0
        self.perdidos = 0
        self.ultima_d = None
        self.ultima_y = 0.0
        self.ultima_ref_t = None
        self.perdidos_naranja = 0
        self.confirmacion_par = 0
        self.motivo_cruce = None
        self.distancia_cruce_cm = None
        self.ref_confirmada = False
        self.naranja_consecutivos = 0
        self.signo = 0
        self.sin_ver = 0
        self.inicio = 0.0

    def recordar_puerta(self, puerta, captura=None, confirmada=True):
        """Only real, current two-sided observations may arm a blind crossing."""
        d, y = float(puerta["x_cm"]), float(puerta["y_cm"])
        if not (math.isfinite(d) and math.isfinite(y) and d > 0):
            return
        self.ultima_d, self.ultima_y = d, y
        self.ultima_ref_t = time.monotonic() if captura is None else captura
        self.ref_confirmada = confirmada

    def cerca_centrada(self):
        return (self.ref_confirmada and self.ultima_d is not None and 0 < self.ultima_d <= DISPARO_CM + 15
                and abs(self.ultima_y) <= TOL_E_CM
                and self.ultima_ref_t is not None
                and 0 <= time.monotonic() - self.ultima_ref_t <= 1.5)

    def autorizar_cruce(self, motivo):
        self.modo = "CIEGO"
        self.motivo_cruce = motivo
        # Mantener el final nominal anterior si se dispara antes de DISPARO_CM.
        extra = max(0., min(umbral_cruce_cm(), self.ultima_d) - DISPARO_CM)
        self.distancia_cruce_cm = AVANCE_CIEGO_CM + extra
        print("CONOS: AVANCE CIEGO | %s | d=%.1f cm, y=%.1f cm | avance=%.1f cm" %
              (motivo, self.ultima_d, self.ultima_y, self.distancia_cruce_cm), flush=True)
        return (0., 0., 0.), True

    def paso(self, frame, inferior, superior, conos, puerta, vel, captura=None):
        """Returns (velocity, start_blind_advance); one call per fresh frame."""
        alto, ancho = frame.shape[:2]
        parar = (0.0, 0.0, 0.0)
        if self.modo in ("FIN", "CIEGO"):
            return parar, False
        # Remember a validated geometric pair BEFORE checking the orange mask.
        # A disappearing pair is an expected event near the gate, not a stop.
        if puerta is not None:
            self.recordar_puerta(puerta, captura)
            if self.cerca_centrada() and self.ultima_d <= umbral_cruce_cm():
                return self.autorizar_cruce("pareja geometrica cercana y centrada")
        par = None
        if puerta is None or self.modo == "NARANJA" or puerta["x_cm"] <= DISPARO_CM + 15:
            par = centro_naranjas(frame, inferior, superior)
        if par is not None and 0 < par[0] <= DISPARO_CM + 15:
            self.modo = "NARANJA"
        # Prefer fresh orange geometry if available, even when the cone
        # shape detector sees zero or one cone. Otherwise use the last close,
        # centered reference, including complete visual disappearance in a
        # fresh frame. Never use a single cone alone to authorize crossing.
        if puerta is None and par is None and self.cerca_centrada():
            return self.autorizar_cruce("perdida de pareja tras referencia cercana centrada")
        if puerta is not None and (self.modo != "NARANJA" or par is None):
            self.modo, self.cuenta = "NORMAL", 0
            self.perdidos_naranja = 0
            self.confirmacion_par = 0
            self.naranja_consecutivos = 0
            return vel, False

        if self.modo == "NORMAL":
            m = None
            if len(conos) == 1:
                m = estimar_cono(conos[0], ancho, alto,
                                 (ancho, alto) == (CAPTURA_ANCHO, CAPTURA_ALTO))
            entrando = self.ultima_d is not None and self.ultima_d < DIST_ENTRADA_CM
            if m is not None and m["x_cm"] < DIST_CONO_CERCA_CM and not entrando:
                self.cuenta += 1
                if self.cuenta >= FRAMES_CERCA:
                    self.modo = "GIRAR"
                    self.signo = 1 if m["y_cm"] > 0 else -1  # cone right -> turn left
                    self.inicio = time.monotonic()
                return parar, False
            self.cuenta = 0
            if self.ultima_d is not None and self.ultima_d < DIST_ENTRADA_CM:
                self.modo = "NARANJA"
            else:
                return vel, False

        if self.modo == "GIRAR":
            if par is not None:
                self.modo = "NARANJA"
            elif time.monotonic() - self.inicio > GIRO_MAX_S:
                self.modo = "FIN"
                return parar, False
            else:
                if not conos:
                    self.sin_ver += 1
                    if self.sin_ver >= FRAMES_SIN_VER:
                        self.signo = -self.signo
                        self.sin_ver = 0
                else:
                    self.sin_ver = 0
                return (0.0, 0.0, SIGNO_W * self.signo * W_BUSQUEDA), False

        if self.modo == "NARANJA":
            if par is None:
                self.confirmacion_par = 0
                self.naranja_consecutivos = 0
                self.perdidos += 1
                # No usable reference: do not guess lateral direction.
                return parar, False
            d, y = par
            self.perdidos = 0
            previa = self.ref_confirmada and self.ultima_ref_t is not None and 0 <= time.monotonic() - self.ultima_ref_t <= 1.5
            self.naranja_consecutivos += 1
            self.recordar_puerta({"x_cm": d, "y_cm": y}, captura,
                                 confirmada=previa or self.naranja_consecutivos >= 2)
            self.perdidos_naranja = 0
            if d <= umbral_cruce_cm() and abs(y) <= TOL_E_CM:
                self.confirmacion_par += 1
                if self.confirmacion_par < 2 and not previa:
                    return parar, False
                return self.autorizar_cruce("dos regiones naranjas cercanas y centradas")
            self.confirmacion_par = 0
            if d <= umbral_cruce_cm():
                return (0.0, SIGNO_VY * -lateral(y, dead_cm=TOL_E_CM, min_v=V_LAT_MIN), 0.0), False
            giro = -math.atan2(y, d + CAM_OFFSET_X_CM)   # + = left
            if abs(giro) < math.radians(TOL_GIRO_DEG):
                w = 0.0
            else:
                w = math.copysign(float(np.clip(abs(KP_CONO * giro), W_CONO_MIN, W_CONO_MAX)), giro)
            vx = V_NARANJA if abs(giro) < math.radians(10) else 0.0
            return (vx, 0.0, SIGNO_W * w), False

        return parar, False


def avance_ciego(bus):
    fin = time.monotonic() + AVANCE_CIEGO_CM * 10 / V_CIEGO
    try:
        while time.monotonic() < fin:
            send_velocity(bus, V_CIEGO, 0, 0)
            time.sleep(0.08)
    finally:
        send_velocity(bus, 0, 0, 0)

def main():
    global ALTURA_CONO_CM, SOLAR_ACTIVO
    parser = argparse.ArgumentParser(description="Seguimiento visual de checkpoints MT9005")
    parser.add_argument("--camara", type=int, default=CAMARA)
    parser.add_argument("--normal", action="store_true", help="No rotar 180 grados")
    parser.add_argument("--patron-ipad", action="store_true", help="Patron de 18 cm, solo pruebas")
    parser.add_argument("--manual", action="store_true", help="Iniciar en exposicion manual")
    parser.add_argument("--sin-aruco", action="store_true", help="Solo pruebas de conos; no analiza ArUco")
    parser.add_argument("--hilos", type=int, default=2, help="Hilos de OpenCV (probar 1, 2 o 4)")
    parser.add_argument("--debug", action="store_true", help="Mostrar video")
    parser.add_argument("--mover", action="store_true", help="Habilitar movimiento")
    args = parser.parse_args()
    args.debug = True  #False     # False = no video
    args.mover = True
    args.sin_aruco = False
    if args.hilos < 1: parser.error("--hilos debe ser positivo")
    cv2.setNumThreads(args.hilos)
    ALTURA_CONO_CM = ALTURA_PATRON_IPAD_CM if args.patron_ipad else ALTURA_REAL_CM
    invertida = CAMARA_INVERTIDA and not args.normal
    clahe = CLAHE_INICIAL
    perfil = PERFIL_INICIAL
    brillo = BRILLO_CAMARA
    detector, diccionario, parametros = crear_detector_aruco()
    cap = abrir_camara(args.camara)
    seguimiento = SeguimientoCheckpoint()
    seguimiento_aruco = SeguimientoArUco()
    auto = EXPOSICION_AUTOMATICA_INICIAL and not args.manual
    exposicion = EXPOSICION_MANUAL
    fijar_exposicion(cap, auto, exposicion, brillo)
    cap.set(cv2.CAP_PROP_GAIN, GANANCIA)
    print("Ganancia leida:", cap.get(cv2.CAP_PROP_GAIN))
    if args.debug:
        cv2.namedWindow(NOMBRE_VIDEO, cv2.WINDOW_AUTOSIZE)
        iniciar_controles_hsv()
    ver_mascara = False  # Para no ocupar toda la pantalla al iniciar.
    modo_ipad = False
    ver_rechazados = False

    print("\nTeclas: Q/ESC salir | M mascara | I perfiles | S captura")
    print("F rotar 180 | H altura real/patron | J/K brillo | C CLAHE | P propiedades | L rescate solar")
    print("A auto/manual | [ exposicion mas oscura | ] exposicion mas clara | D rechazados")
    print(f"Calibracion: X(cm)={FOCAL_EFECTIVA_PX * ALTURA_CONO_CM:.0f}/h_px "
          f"(solo para {CAPTURA_ANCHO}x{CAPTURA_ALTO})")
    print("Ejes: X adelante | Y derecha | Z arriba | yaw + antihorario (izquierda)")
    print("Exposicion inicial:", "AUTOMATICA" if auto else f"MANUAL {exposicion}",
          "| brillo:", brillo)
    
    bus = SMBus(I2C_BUS)
    mover = args.mover
    hsv_anterior = None
    frames_solo = 0
    maniobra = Maniobra()
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("No se recibe video de la camara.")
                break
            if invertida:
                frame = cv2.rotate(frame, cv2.ROTATE_180)
            if args.debug:
                inferior, superior = obtener_hsv_original()
            else:
                v = HSV_ORIGINAL
                inferior = np.array([v["H min"], v["S min"], v["V min"]], dtype=np.uint8)
                superior = np.array([v["H max"], v["S max"], v["V max"]], dtype=np.uint8)
            hsv_actual = (tuple(inferior), tuple(superior))
            if hsv_anterior is not None and hsv_actual != hsv_anterior and not modo_ipad:
                seguimiento.reiniciar()
            hsv_anterior = hsv_actual
            vista, mascara, datos = procesar_frame(frame, detector, diccionario,
                                                    parametros, inferior, superior,
                                                    modo_ipad, seguimiento, ver_rechazados,
                                                    perfil == "tolerante", clahe, seguimiento_aruco, fusion=perfil=="fusion", analizar_aruco=not args.sin_aruco, dibujar=args.debug)
            datos.update(camara_invertida=invertida, exposicion_auto=auto,
                         exposicion_manual_solicitada=exposicion, brillo_solicitado=brillo)
            
            vel = calcular_velocidad(seguimiento.filtrado) if mover else (0.0, 0.0, 0.0)
            vel_solo = velocidad_cono_solo(datos["conos"], frame.shape[1], frame.shape[0])
            frames_solo = frames_solo + 1 if vel_solo is not None else 0
            if mover and seguimiento.filtrado is None and frames_solo >= FRAMES_CONO_SOLO:
                vel = vel_solo
            
            if mover:
                vel, ciego = maniobra.paso(frame, inferior, superior, datos["conos"],
                                           seguimiento.filtrado, vel)
                print("modo:", maniobra.modo)
                if ciego:
                    print("Avance ciego")
                    try:
                        avance_ciego(bus)
                    except OSError as exc:
                        print("I2C error:", exc)
                    for _ in range(5):
                        cap.grab()   # drop old frames
                    maniobra.reiniciar()
                    seguimiento.reiniciar()
                    frames_solo = 0
                    mover = False    # stop after crossing
                    vel = (0.0, 0.0, 0.0)
                
                
            try:
                if not send_velocity(bus, *vel) and mover:
                    print("NACK")
            except OSError as exc:
                print("I2C error:", exc)
            if not args.debug:
                print(f"mover={mover} | conos={datos['n_conos']} | pareja={datos['hay_pareja']} | "
                      f"{seguimiento.estado} | v={vel}")
                continue
                
            texto(vista, f"H={ALTURA_CONO_CM:g}cm | {'INV' if invertida else 'NORMAL'} | {'AUTO' if auto else exposicion} | B={brillo} | SOL {'ON' if SOLAR_ACTIVO else 'OFF'} | {datos['procesamiento_ms']:.0f}ms",
                  8, vista.shape[0]-76-8, (180,210,210), .42)
            cv2.imshow(NOMBRE_VIDEO, vista)
            if ver_mascara:
                cv2.imshow(NOMBRE_MASCARA, mascara)
            tecla = cv2.waitKey(1) & 0xFF
            if 65 <= tecla <= 90:
                tecla += 32
            if tecla == ord("v"):
                mover = not mover
                print("Movement:", mover)
            elif tecla in (ord("q"), 27):
                break
            if tecla == ord("m"):
                ver_mascara = not ver_mascara
                if not ver_mascara:
                    try:
                        cv2.destroyWindow(NOMBRE_MASCARA)
                    except cv2.error:
                        pass
            elif tecla == ord("d"):
                ver_rechazados = not ver_rechazados
            elif tecla == ord("r"):
                seguimiento.reiniciar()
                seguimiento_aruco.reiniciar()
                print("Seguimiento reiniciado (sin cambiar el checkpoint).")
            elif tecla == ord("i"):
                seguimiento.reiniciar()
                perfiles = ("fusion", "original", "tolerante", "ipad")
                perfil = perfiles[(perfiles.index(perfil)+1)%len(perfiles)]
                modo_ipad = perfil == "ipad"
                print("Perfil:", perfil)
            elif tecla == ord("f"):
                invertida = not invertida
                seguimiento.reiniciar()
                seguimiento_aruco.reiniciar()
                print("Rotacion 180:", invertida)
            elif tecla == ord("h"):
                ALTURA_CONO_CM = ALTURA_PATRON_IPAD_CM if ALTURA_CONO_CM == ALTURA_REAL_CM else ALTURA_REAL_CM
                seguimiento.reiniciar()
                print("Altura utilizada:", ALTURA_CONO_CM, "cm")
            elif tecla == ord("l"):
                SOLAR_ACTIVO = not SOLAR_ACTIVO
                seguimiento.reiniciar()
                print("Rescate solar:", SOLAR_ACTIVO)
            elif tecla == ord("c"):
                clahe = not clahe
                seguimiento.reiniciar()
                print("CLAHE auxiliar:", clahe)
            elif tecla in (ord("j"), ord("k")):
                brillo = max(0,min(255, brillo + (5 if tecla == ord("k") else -5)))
                seguimiento.reiniciar()
                seguimiento_aruco.reiniciar()
                fijar_exposicion(cap, auto, exposicion, brillo)
            elif tecla == ord("p"):
                if os.name == "nt":
                    try:
                        cap.set(cv2.CAP_PROP_SETTINGS, 1)
                        seguimiento.reiniciar()
                        seguimiento_aruco.reiniciar()
                    except cv2.error as exc:
                        print("Propiedades no disponibles:", exc)
                else:
                    print("Propiedades nativas: solo DirectShow en Windows.")
            elif tecla == ord("s"):
                carpeta = Path(__file__).resolve().parent / "capturas_MT9005"
                carpeta.mkdir(parents=True, exist_ok=True)
                marca = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                f1 = carpeta / f"c270_original_{marca}.png"
                f2 = carpeta / f"c270_analisis_{marca}.png"
                cv2.imwrite(str(f1), frame)
                cv2.imwrite(str(f2), vista)
                f3 = carpeta / f"c270_datos_{marca}.json"
                # Lectura del backend: no garantiza exposicion optica efectiva.
                for campo, prop in (("exposicion_leida",cv2.CAP_PROP_EXPOSURE),
                                    ("autoexposicion_leida",cv2.CAP_PROP_AUTO_EXPOSURE),
                                    ("brillo_leido",cv2.CAP_PROP_BRIGHTNESS),
                                    ("ganancia_leida",cv2.CAP_PROP_GAIN)):
                    try: datos[campo] = float(cap.get(prop))
                    except cv2.error: datos[campo] = None
                f3.write_text(json.dumps(datos, indent=2, default=lambda x: x.item() if isinstance(x,np.generic) else str(x)), encoding="utf-8")
                print("Guardado:", f1, f2, f3)
            elif tecla == ord("a"):
                seguimiento.reiniciar()
                seguimiento_aruco.reiniciar()
                auto = not auto
                fijar_exposicion(cap, auto, exposicion, brillo)
                print("Exposicion:", "AUTO" if auto else f"MANUAL {exposicion}")
            elif tecla in (ord("["), ord("]")):
                seguimiento.reiniciar()
                seguimiento_aruco.reiniciar()
                exposicion = max(-13, min(-1, exposicion + (1 if tecla == ord("]") else -1)))
                auto = False
                fijar_exposicion(cap, auto, exposicion, brillo)
                print("Exposicion manual ahora:", exposicion)
    finally:
        try:
            send_velocity(bus, 0, 0, 0)
        except OSError:
            pass
        bus.close()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
