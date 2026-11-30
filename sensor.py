
from motor import PlantaMotor

class Sensor:
    def __init__(self, id_sensor: str, motor: PlantaMotor):
        self.id_sensor = id_sensor
        self.motor = motor
        self.vel = 0.0

    def medir_vel(self) -> float:
        # Lee la velocidad real del motor
        vel_real = self.motor.get_vel()
        self.vel = vel_real
        return self.vel

import numpy as np
from motor import PlantaMotor

class Sensor:
    """
    Representa el sensor que mide la velocidad del motor para calibrar el controlador PID, tiene ruido.

    Atributos:
    id_sensor (str): El nombre del sensor
    motor (PlantaMotor): El motor cuya velocidad se mide
    vel (float): Velocidad del motor medido (RPM)
    desviacion_ruido (float): Desviación estandar del ruido gaussiano aplicado
    rng (np.random.Generator): generador de ruido aleatorio dependiente de semilla, para simular ruido.
    vector_ruido (np.ndarray): vector pre-generado de ruido gaussiano para la simulación
    paso_actual (int): Cuenta de pasos
    """

    def __init__(self, 
                 id_sensor: str, 
                 motor: PlantaMotor, 
                 desviacion_ruido: float = 10.0, 
                 semilla: int = 42):
        
        self.id_sensor = id_sensor
        self.motor = motor
        self.vel = 0.0
        self.desviacion_ruido = desviacion_ruido
        self._rng = np.random.default_rng(semilla)
        self._vector_ruido: np.ndarray = np.array([], dtype=float)
        self._paso_actual = 0

    def preparar_ruido(self, n_pasos: int) -> None:
        """Metodo que pre-genera el vector de ruido y reinicia contador"""
        self._vector_ruido = self._rng.normal(
            loc=0.0, scale=self.desviacion_ruido, size=n_pasos
        )
        self._paso_actual = 0

    def medir_vel(self) -> float:
        """Metodo que lee la velocidad del motor y añade ruido si se indica 'paso', añade ruido."""
        vel_real = self.motor.get_vel()
        if self._paso_actual < len(self._vector_ruido):
            self.vel = vel_real + float(self._vector_ruido[self._paso_actual])
            self._paso_actual += 1
        else:
            self.vel = vel_real
        return self.vel
    

