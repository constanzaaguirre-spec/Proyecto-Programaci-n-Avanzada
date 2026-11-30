import numpy as np
from buffer import ProcesadorFiltroError

class ControladorPIDOptimizado:
    """
    Controlador que regula voltaje inyectado al sistema para reducir error
    
    Args:
    kp (float): ganancia proporcional
    ki (float): ganancia integral
    kd (float): ganancia derivativa
    limite_integral (float): limite con el cual se calcula control integral
    umbral_ruido (float): nivel de ruido a partir del cual se reduce alpha y se apaga D
    umbral_critico (float): nivel máximo de ruido que activa el paro de emergencia
    filtro (ProcesadorFiltroError): administra el buffer de errores y calcula EMA
    error_int (float): acumulador del error integral
    error_prev (float): error de la iteración anterior
    alerta_ruido (bool): indica si la protección contra ruido alto está activa
    """
    def __init__(self, 
                 kp: float, 
                 ki: float, 
                 kd: float, 
                 tamano_memoria: int = 10, 
                 limite_integral: float = 500.0, 
                 umbral_ruido: float = 15.0,
                 umbral_critico: float = 50.0,):
        
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.limite_integral = limite_integral
        self.umbral_ruido = umbral_ruido
        self.umbral_critico = umbral_critico
        self.filtro = ProcesadorFiltroError(tamano_memoria)
        self.error_int = 0.0
        self.error_prev = 0.0
        self.alerta_ruido = False

    def gestionar_ruido_alto(self) -> tuple:
        """Metodo que evalua el ruido del buffer y ajusta la estrategia de control."""
        if len(self.filtro.historial) >= 4:
            arr = np.array(self.filtro.historial, dtype=float)
            ruido_estimado = float(np.std(np.diff(arr, n=2)) / np.sqrt(6))
        else:
            ruido_estimado = 0.0
        if ruido_estimado >= self.umbral_critico:
            self.alerta_ruido = True
            return 0.2, False, True

        if ruido_estimado >= self.umbral_ruido:
            self.alerta_ruido = True
            return 0.2, False, False

        self.alerta_ruido = False
        return 0.6, True, False
        
    def calcular_voltaje(self, 
                         setpoint: float, 
                         lectura: float, 
                         dt: float, 
                         usar_filtro: bool = True) -> float:
        """Metodo que aplica control proporcional, derivativo e integral para determinar voltaje"""
        error_bruto = setpoint - lectura
        self.filtro.registrar_error(error_bruto)

        alpha, usar_derivativo, paro_emergencia = self.gestionar_ruido_alto()

        if paro_emergencia:
            return 0.0

        error = (self.filtro.obtener_error_suavizado(alpha=alpha) 
                 if usar_filtro 
                 else error_bruto)

        P = self.kp * error

        self.error_int = float(np.clip(self.error_int + error * dt, 
                                       -self.limite_integral, 
                                       self.limite_integral))
        I = self.ki * self.error_int
        
        if usar_derivativo and dt > 0.0:
            derivada = (error - self.error_prev) / dt
        else:
            derivada = 0.0
        D = self.kd * derivada

        self.error_prev = error
        return P + I + D