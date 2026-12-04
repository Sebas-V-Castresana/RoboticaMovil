"""Latest-frame camera pipeline and non-blocking cone maneuver."""
import threading
import time
import math
import cv2
import numpy as np
import vision_MT9005_C270_v10_optimizada as V
from control_robusto import LateralPulse

STOP=(0.,0.,0.)
MAX_FRAME_AGE=.55
PULSE_MAX=.18  # giro de busqueda; Y usa LateralPulse
LAT_MIN = LateralPulse.MIN_SPEED
SETTLE=.12
PUERTA_USAR_YAW=False
PUERTA_Y_MAX_CM=12.5

class NavegadorConos:
    def __init__(self, capture_factory=None):
        cv2.setNumThreads(1)
        h=V.HSV_ORIGINAL
        self.inf=np.array([h['H min'],h['S min'],h['V min']],np.uint8)
        self.sup=np.array([h['H max'],h['S max'],h['V max']],np.uint8)
        self.activo=True; self.error=None; self.gen=0; self.aruco=False; self.analizar=True
        self.ultimo=None; self.raw=None; self.visto=-1; self.exposure_read=None
        self.settings=(V.EXPOSICION_MANUAL,V.PERFIL_INICIAL,False)
        self.maniobra=V.Maniobra(); self.iniciar()
        self.capture_factory=capture_factory or V.abrir_camara
        self.hilo=threading.Thread(target=self._capturar,daemon=True)
        self.proc=threading.Thread(target=self._leer,daemon=True)
        self.hilo.start(); self.proc.start()
    def set_exposure(self,exp,profile=None,auto=False):
        self.settings=(int(exp),profile or self.settings[1],bool(auto)); self.gen+=1
    def _capturar(self):
        cap=None
        try:
            cap=self.capture_factory(V.CAMARA); cap.set(cv2.CAP_PROP_BUFFERSIZE,1); cap.set(cv2.CAP_PROP_GAIN,V.GANANCIA)
            last=None; n=0
            while self.activo:
                cfg=self.settings
                if cfg!=last:
                    V.fijar_exposicion(cap,cfg[2],cfg[0],V.BRILLO_CAMARA,verbose=False)
                    self.exposure_read=cap.get(cv2.CAP_PROP_EXPOSURE); last=cfg
                gen=self.gen
                ok,frame=cap.read(); t=time.monotonic()
                if not ok:
                    time.sleep(.04); continue
                if V.CAMARA_INVERTIDA: frame=cv2.rotate(frame,cv2.ROTATE_180)
                n+=1; self.raw=(n,gen,t,frame)
                time.sleep(.005)
        except Exception as e: self.error=str(e)
        finally:
            if cap is not None: cap.release()
    def _leer(self):
        try:
            seg=V.SeguimientoCheckpoint(); seg_ar=V.SeguimientoArUco(); ar=None; gen=-1; last=-1
            while self.activo:
                r=self.raw
                if r is None or r[0]==last or not self.analizar:
                    time.sleep(.015); continue
                n,g,t,frame=r; last=n
                if g!=self.gen: continue
                if g!=gen:
                    gen=g; seg.reiniciar(); seg_ar.reiniciar()
                if frame.shape[:2]!=(V.CAPTURA_ALTO,V.CAPTURA_ANCHO):
                    self.error='Resolucion distinta de 1280x720: calibracion invalida'; continue
                start=time.perf_counter(); profile=self.settings[1]; aruco=self.aruco
                if aruco:
                    if ar is None: ar=V.crear_detector_aruco()
                    corners,ids,_=V.detectar_aruco(frame,*ar)
                    targets=[p for p,i in zip(corners,ids) if i==V.ARUCO_ID_OBJETIVO]
                    pose=V.estimar_pose_aruco(targets[0],frame.shape[1],frame.shape[0]) if len(targets)==1 else None
                    stable=seg_ar.actualizar(pose,time.monotonic())
                    datos={'n_conos':0,'conos':[],'aruco':{'pose_estable':stable},'procesamiento_ms':(time.perf_counter()-start)*1000}; puerta=None
                else:
                    if seg.estado=='ESPERAR_ODOM': seg.reiniciar()
                    _,_,datos=V.procesar_frame(frame,None,None,None,self.inf,self.sup,profile=='ipad',seg,False,profile=='tolerante',V.CLAHE_INICIAL,None,fusion=profile=='fusion',analizar_aruco=False,dibujar=False)
                    puerta=seg.filtrado
                if gen==self.gen:
                    self.ultimo=(n,gen,frame,datos,puerta,t)
                time.sleep(.025)
        except Exception as e: self.error=str(e)
    def iniciar(self):
        self.maniobra.reiniciar(); self.frames_solo=0; V._DIR[0]=0
        self.search_turn=0.; self.vel=STOP; self.until=0.; self.next_frame_after=0.; self.blind_until=None; self.t_res=time.monotonic(); self.maniobra_gen=self.gen
        self.lat=LateralPulse(); self.lat_active=False; self.lat_status="ESPERA"; self.lat_y=None; self.lat_duration=0.
    def reiniciar(self):
        self.gen+=1; self.iniciar()
    def _nuevo(self):
        r=self.ultimo
        if r is None or r[0]==self.visto or r[1]!=self.gen or time.monotonic()-r[5]>MAX_FRAME_AGE: return None
        self.visto=r[0]; return r
    def paso(self,bus):
        now=time.monotonic()
        if self.blind_until is not None:
            if now>=self.blind_until:
                V.send_velocity(bus,*STOP); self.blind_until=None; return True
            V.send_velocity(bus,V.V_CIEGO,0,0); return False
        if self.maniobra_gen != self.gen:
            self.iniciar()  # exposure/profile change invalidates pre-crossing evidence
        if now<self.until:
            V.send_velocity(bus,*self.vel); return False
        # Anchor settling to the ACTUAL zero write, not the planned deadline.
        if self.lat_active:
            V.send_velocity(bus,*STOP)
            self.lat_active=False; self.vel=STOP; self.until=0.
            self.next_frame_after=time.monotonic()+LateralPulse.SETTLE_TIME
            self.lat_status="ASENTANDO"
            return False
        # Stop before trusting another measurement, reject captures made during a correction.
        self.vel=STOP
        r=self._nuevo()
        if r is not None and r[5]>=self.next_frame_after:
            _,_,frame,datos,puerta,t=r; self.t_res=now
            vel=STOP
            if puerta is not None:
                self.search_turn=0.
                f=dict(puerta)
                if not PUERTA_USAR_YAW or f['yaw_deg'] is None: f['yaw_deg']=0.
                vel=V.calcular_velocidad(f)
                if abs(f['y_cm'])>PUERTA_Y_MAX_CM: vel=(0.,vel[1],vel[2])
            solo=V.velocidad_cono_solo(datos['conos'],frame.shape[1],frame.shape[0])
            self.frames_solo=self.frames_solo+1 if solo is not None else 0
            if puerta is None and self.frames_solo>=V.FRAMES_CONO_SOLO: vel=solo
            self.vel,ciego=self.maniobra.paso(frame,self.inf,self.sup,datos['conos'],puerta,vel,captura=t)
            if ciego:
                self.vel=(V.V_CIEGO,0.,0.)
                V.send_velocity(bus,*self.vel)
                self.blind_until=time.monotonic()+self.maniobra.distancia_cruce_cm*10/V.V_CIEGO
                self.lat_status="CIEGO"; self.lat_y=None
                return False
            # Use the measured gate error in BOTH geometric and orange modes.
            # Never search laterally on a single cone or an old reference.
            y=None
            if self.maniobra.modo == "NARANJA" and self.maniobra.ultima_ref_t == t:
                y=self.maniobra.ultima_y
            elif self.maniobra.modo == "NORMAL" and puerta is not None:
                y=puerta['y_cm']
            self.lat_y=y
            if y is None: self.lat_status="SIN REFERENCIA Y"
            if y is not None and abs(y)>V.TOL_E_CM:
                speed,duration=self.lat.plan(y,LAT_MIN,V.TOL_E_CM)
                self.vel=(0.,-V.SIGNO_VY*speed,0.)
                self.lat_duration=duration; self.lat_status="PULSO Y"
                # Send first, then time from acknowledged command. No sleeping here.
                V.send_velocity(bus,*self.vel)
                self.until=time.monotonic()+duration; self.lat_active=True
                print(f"CONOS Y: error={y:+.2f} cm | vy={self.vel[1]:+.0f} mm/s | pulso={duration:.2f} s | sin progreso={self.lat.stalls}",flush=True)
                return False
            if y is not None:
                self.lat.reset(); self.lat_status="CENTRADO"
            if any(self.vel):
                if puerta is None and abs(self.vel[2])>0:
                    self.search_turn+=abs(self.vel[2])*(PULSE_MAX+.1)
                    if self.search_turn>math.radians(45):
                        self.maniobra.modo='FIN'; self.vel=STOP
                elif puerta is not None: self.search_turn=0.
                correcting=abs(self.vel[1])>0 or abs(self.vel[2])>0
                duration=PULSE_MAX if correcting else .22
                # Other actions (yaw/forward) retain their existing bounds.
                if abs(self.vel[1])>0:
                    self.vel=(self.vel[0],0.,self.vel[2])  # no Y without valid gate
                if duration<=.01: self.vel=STOP
                self.until=now+duration
                self.next_frame_after=self.until+SETTLE if correcting else now
        V.send_velocity(bus,*self.vel)
        return False
    def hay_conos(self):
        r=self.ultimo
        return bool(r and r[1]==self.gen and time.monotonic()-r[5]<=MAX_FRAME_AGE and r[3]["n_conos"]>0)
    def pose_aruco(self):
        r=self.ultimo
        if r is None or r[1]!=self.gen or time.monotonic()-r[5]>MAX_FRAME_AGE: return None
        return r[3].get('aruco',{}).get('pose_estable')
    def cerrar(self):
        self.activo=False
        self.proc.join(timeout=1); self.hilo.join(timeout=1)
