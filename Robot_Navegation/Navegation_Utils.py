# General utilities para el módulo de navegación
from enum import Enum

import numpy as np
from control_robusto import twist_step


class SensorObject:
    """Clase para guardar los valores de los sensores"""

    class direcciones(Enum):
        Derecha = 1
        Izquierda = 0

    def __init__(self, distance: float, angle: int):
        self.distance = distance

        # Para la dirección solo importa si está a la izquierda o deracha del robot
        if angle <= 90:
            self.direction = self.direcciones.Izquierda

        elif angle > 90:
            self.direction = self.direcciones.Derecha


class Node:
    """Nodos para los grafos de navegación"""

    def __init__(
        self,
        name: str,
        odom: dict,
        vel: dict,
        right: "Node" = None,
        left: "Node" = None,
        up: "Node" = None,
        down: "Node" = None,
    ):
        self.right = right
        self.left = left
        self.up = up
        self.down = down
        self.name = name
        self.odom = odom
        self.vel = vel

    def __str__(self):
        return self.name

    def update(self, side: str, node: "Node"):
        match (side):
            case "left":
                self.left = node

            case "right":
                self.right = node

            case "up":
                self.up = node

            case "down":
                self.down = node


class Map:
    """Grafo que se usa como mapa para la navegación"""

    def __init__(self, start: Node):
        self.start = start
        self.current = start

    def forward(self):
        self.current = self.current.right

    def backward(self):
        self.current = self.current.left


class Robot:
    """Robot implementado"""

    def __init__(self, x: float, y: float, θ: float, vx: float, vy: float, ω: float):
        self.x = x
        self.y = y
        self.θ = θ
        self.vx = vx  # Velocidades en plano del robot
        self.vy = vy  # Velocidades en plano del robot
        self.ω = ω  # Velocidades en plano del robot

    def update(self, dt: float):
        self.x, self.y, self.θ = twist_step(self.x, self.y, self.θ, self.vx, self.vy, self.ω, dt)

    def changeX(self, x: float):
        self.x = x

    def changeY(self, y: float):
        self.y = y

    def changeZ(self, θ: float):
        self.θ = θ

    def speedX(self, vx: float):
        self.vx = vx

    def speedY(self, vy: float):
        self.vy = vy

    def speedZ(self, ω: float):
        self.ω = ω

    def get_rotMatrix(self):
        from scipy.spatial.transform import Rotation as R
        return R.from_euler("z", self.θ)

    def get_cords(self):
        return print(
            f"El robot se encuentra en: x = {self.x}, y = {self.y} con orientacion: theta, = {np.rad2deg(self.θ)}"
        )

    def set_speed(self, speed: dict):
        self.speedX(speed["x"])
        self.speedY(speed["y"])
        self.speedZ(speed["ω"])
