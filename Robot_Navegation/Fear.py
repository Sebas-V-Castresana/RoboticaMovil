# Implementación de comportamiento de miedo en el robot móvil
# Se controla las velocidades en x y y del robot
# Conforme se acerqupe el objeto, el robot va a desacelerar hasta estar al frente del mismo
from enum import Enum
from time import sleep

from Navegation_Utils import SensorObject, direction


class States(Enum):
    IDLE = 0
    WALK = 1
    RUN = 2


X_IDLE = 100
Y_IDLE = 0
X_WALK = 100
Y_WALK = 100
X_RUN = 150
Y_RUN = 150


class FearFSM:
    """Clase para implementar la máquina de estados de miedo"""

    def __init__(self, walk_threshold: float, run_threshold: float):
        self.Current_State = States.IDLE
        self.walk_threshold = walk_threshold
        self.run_threshold = run_threshold

    def update(self, sensors: SensorObject) -> States:
        """Revisar la lógica de estado siguiente y devolver el siguiente estado"""
        match self.Current_State:
            case States.IDLE:
                if sensors.distance >= self.walk_threshold:
                    self.Current_State = States.WALK

            case States.WALK:
                if sensors.distance >= self.run_threshold:
                    self.Current_State = States.RUN

                elif sensors.distance < self.walk_threshold:
                    self.Current_State = States.IDLE

            case States.RUN:
                if sensors.distance < self.run_threshold:
                    self.Current_State = States.WALK

        return self.Current_State

    def apply(self, sensors: SensorObject) -> dict:
        """Revisar el estado actual y ejecutar la salida del estado"""
        match self.Current_State:
            case States.IDLE:
                return {"x": X_IDLE, "y": Y_IDLE}

            case States.WALK:
                if sensors.direction == direction.Derecha:
                    return {"x": X_WALK, "y": Y_WALK}

                elif sensors.direction == direction.Izquierda:
                    return {"x": X_WALK, "y": -Y_WALK}

            case States.RUN:
                if sensors.direction == direction.Derecha:
                    return {"x": X_RUN, "y": Y_RUN}

                elif sensors.direction == direction.Izquierda:
                    return {"x": X_RUN, "y": -Y_RUN}



"""

# SIMULACIÓN PARA VERIFICAR
FSM = FearFSM(0.4, 0.6)
objeto = SensorObject(0.2, 110)
velocidades = {}

for i in range(25):
    velocidades = FSM.apply(objeto)
    print(f"Las velocidades son: {velocidades}")
    print(f"El estado es: {FSM.Current_State}")

    # Update objeto
    if 3 <= i <= 13:
        objeto.distance += 0.05

    if 13 < i <= 23:
        objeto.distance -= 0.05

    print(f"objeto a: {objeto.distance} con direccion: {objeto.direction}\n")

    FSM.update(objeto)
    sleep(0.1)
"""