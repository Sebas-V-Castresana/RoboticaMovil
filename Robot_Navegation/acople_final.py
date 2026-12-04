"""Acople final: ID confirmado, distancia y parada; sin dependencias de GUI.
Distancias de vision desde el lente; ToF desde su propio origen (calibrado).
No se ordena avance a ciegas cuando desaparece el marcador.
"""
import math
from control_robusto import LateralPulse, clamp

OBJETIVO_CM = 20.0
DIST_MIN_CM = 18.0
DIST_MAX_CM = 23.0
TOL_Y_CM = 3.0
MAX_EDAD_S = .55
MAX_ESPERA_S = 60.0
TOF_MEMORIA_S = 3.0
TOF_MAX_X_VISTO_CM = 27.0
TOF_ANGULO_MAX = 10.0
STOP = (0., 0., 0.)

class AcopleFinal:
    def __init__(self, ahora):
        self.inicio = ahora
        self.gen = None
        self.ultimo_id = None
        self.ultimo_centrado = None
        self.confirmaciones = 0
        self.tof_confirmaciones = 0
        self.lat = LateralPulse()
        self.pulso_fin = 0.
        self.asentar_hasta = 0.
        self.vy = 0.
        self.estado = 'BUSCAR ID 1'
        self.distancia = None
        self.fuente = None
        self.id_confirmado = False
        self.completado = False

    def paso(self, ahora, r, gen, lecturas, id_objetivo, minimo_y=70.):
        if self.completado:
            return STOP, True
        if ahora-self.inicio > MAX_ESPERA_S:
            raise RuntimeError('ArUco: tiempo agotado sin confirmar acople; reiniciar desde fin')
        if gen != self.gen:
            self.gen = gen; self.ultimo_id = None; self.ultimo_centrado = None
            self.confirmaciones = self.tof_confirmaciones = 0
            self.lat.reset(); self.pulso_fin = self.asentar_hasta = 0.; self.vy = 0.
        dato = r[3].get('aruco', {}) if r and r[1]==gen and 0 <= ahora-r[5] <= MAX_EDAD_S else {}
        p = dato.get('pose_estable') if dato.get('id_objetivo')==id_objetivo and dato.get('detectado') else None
        valido = bool(p and all(math.isfinite(p.get(k,float('nan'))) for k in ('x_cm','y_cm')) and p['x_cm']>0)
        nuevo = bool(valido and r[0]!=self.ultimo_id)
        if nuevo: self.ultimo_id=r[0]
        # Torreta: solo retornos nuevos, validos, cerca del eje frontal.
        tof = [d*math.cos(math.radians(a))/10 for d,a,s in (lecturas or [])
               if s=='ToF' and abs(a)<=TOF_ANGULO_MAX and math.isfinite(d) and 0<d<=1500]
        if tof and min(tof)<DIST_MIN_CM:
            self.ultimo_centrado=None
            raise RuntimeError('ArUco: ToF frontal demasiado cerca; parada')
        if lecturas is None:
            self.confirmaciones=self.tof_confirmaciones=0
            self.ultimo_centrado=None
            self.pulso_fin=0.; self.vy=0.
            self.estado='ESPERAR TORRETA'; return STOP,False
        if not valido:
            # No continue lateral or forward motion on a lost target.
            if self.pulso_fin:
                self.asentar_hasta=ahora+LateralPulse.SETTLE_TIME
            self.pulso_fin=0.; self.vy=0.; self.confirmaciones=0
            self.estado=f'BUSCAR ID {id_objetivo} (detenido)'
            # A close, previously centered marker may leave the image. The ToF
            # can confirm the final range while stationary, never authorize motion.
            if self.ultimo_centrado and ahora-self.ultimo_centrado[0]<=TOF_MEMORIA_S:
                if tof:
                    self.tof_confirmaciones=self.tof_confirmaciones+1 if DIST_MIN_CM<=min(tof)<=DIST_MAX_CM else 0
                if self.tof_confirmaciones>=2:
                    self.distancia=min(tof); self.fuente='ToF + ID previo'; self.completado=True
                    self.estado='FINALIZADO'; return STOP,True
                self.estado='ID previo confirmado; esperando ToF, detenido'
            else:
                self.tof_confirmaciones=0; self.ultimo_centrado=None
            return STOP,False
        x,y=float(p['x_cm']),float(p['y_cm']); self.id_confirmado=True
        self.distancia=x; self.fuente='camara'; self.tof_confirmaciones=0
        if x<DIST_MIN_CM:
            raise RuntimeError('ArUco: distancia visual menor de 18 cm; parada')
        # Never keep a fallback certificate after an off-center or far pose.
        if abs(y)>TOL_Y_CM or x>TOF_MAX_X_VISTO_CM: self.ultimo_centrado=None
        if self.pulso_fin:
            if ahora<self.pulso_fin and abs(y)>TOL_Y_CM and y*self.vy>0:
                return (0.,self.vy,0.),False
            self.pulso_fin=0.; self.vy=0.; self.asentar_hasta=ahora+LateralPulse.SETTLE_TIME
            self.estado='ASENTAR Y'; return STOP,False
        if ahora<self.asentar_hasta or r[5]<self.asentar_hasta:
            return STOP,False
        if abs(y)>TOL_Y_CM:
            self.confirmaciones=0
            if nuevo:
                self.vy,duracion=self.lat.plan(y,minimo_y,TOL_Y_CM)
                self.pulso_fin=ahora+duracion
                self.estado=f'CENTRAR Y={y:+.1f} cm'
                return (0.,self.vy,0.),False  # visual Y derecha; Teensy +Y derecha
            return STOP,False
        self.lat.reset()
        if nuevo and x<=TOF_MAX_X_VISTO_CM:
            self.ultimo_centrado=(r[5],x,y)
        if x<=DIST_MAX_CM:
            self.estado=f'CONFIRMAR ID {id_objetivo} a {x:.1f} cm'
            if nuevo:
                if self.confirmaciones==0:
                    self.confirmaciones=1; self.asentar_hasta=ahora+.20
                else:
                    self.confirmaciones+=1
            if self.confirmaciones>=2:
                self.completado=True; self.estado='FINALIZADO'; return STOP,True
            return STOP,False
        self.confirmaciones=0
        # Direct ArUco range: do not reuse cone geometry/offset or yaw.
        self.estado=f'APROXIMAR ID {id_objetivo} a {x:.1f} cm'
        return (clamp((x-OBJETIVO_CM)*2,35.,60.),0.,0.),False
