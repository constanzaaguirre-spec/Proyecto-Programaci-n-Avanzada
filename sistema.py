from motor import PlantaMotor
from sensor import Sensor
from control import ControladorPIDOptimizado

class SistemaLazoCerrado:
    """
    El sistema donde se conectan todos los elementos 
    para controlar el flujo de voltaje para llegar al RPM objetivo

    Atributos:
    motor (PlantaMotor): motor DC que se controla.
    sensor (Sensor): sensor de velocidad
    pid (ControladorPIDOptimizado): controlador PID
    setpoint (float): velocidad objetivo en RPM
    dt (float): intervalo de muestreo en segundos
    tiempo_actual (float): reloj acumulado de la simulacion
    log_tiempo (list): historial de los instantes de tiempo registrados
    log_vel (list): historial de la velocidad real del motor en cada paso
    log_voltaje (list): historial del voltaje calculado por el PID en cada paso
    """
    def __init__(self, motor: PlantaMotor, sensor: Sensor, pid: ControladorPIDOptimizado, 
                 setpoint: float, dt: float = 0.01):
        self.motor = motor
        self.sensor = sensor
        self.pid = pid
        self.setpoint = setpoint
        self.dt = dt
        self.tiempo_actual = 0.0


        self.log_tiempo = []
        self.log_vel = []
        self.log_voltaje = []

    def ejecutar_paso(self, usar_filtro: bool = True) -> dict:
        """Ejecuta una iteración del lazo cerrado en el tiempo dt."""
        vel_real = self.motor.get_vel()
        lectura_sensor = self.sensor.medir_vel()
        

        
        voltaje_calculado = self.pid.calcular_voltaje(
            setpoint=self.setpoint, 
            lectura=lectura_sensor, 
            dt=self.dt, 
            usar_filtro=usar_filtro
        )

        
        self.motor.aplicar_Vol(V=voltaje_calculado, dt=self.dt)

        self.tiempo_actual += self.dt
        

        self.log_tiempo.append(self.tiempo_actual)
        self.log_vel.append(vel_real)
        self.log_voltaje.append(voltaje_calculado)

        return {
            "tiempo": self.tiempo_actual,
            "vel_real": vel_real,
            "vel_medida": lectura_sensor,
            "voltaje": voltaje_calculado
        }

    def simular(self, tiempo_total: float, usar_filtro: bool = True):
        """Ejecuta el lazo de control durante una duración completa en segundos."""
        pasos = int(tiempo_total / self.dt)
        
        for _ in range(pasos):
            self.ejecutar_paso(usar_filtro=usar_filtro)