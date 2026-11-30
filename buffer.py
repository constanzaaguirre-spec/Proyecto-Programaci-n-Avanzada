import numpy as np
from collections import deque

class ProcesadorFiltroError:
    """
    Gestiona la memoria histórica de errores usando una cola FIFO optimizada
    y aplica filtrado mediante recursividad matemática.

    Atributos:
    historial (collections.deque): almacena el registro de los errores más recientes en formato float,
    su largo maximo lo define tamano_buffer.
    """
    def __init__(self, tamano_buffer: int):
        self.historial = deque(maxlen=tamano_buffer)

    def ver_historial(self):
        """Metodo que devuelve el historial"""
        return self.historial
        
    def registrar_error(self, error_actual: float):
        """Metodo que agrega error al historial"""
        self.historial.append(error_actual)
        
    def obtener_error_suavizado(self, alpha: float = 0.5) -> float:
        """Metodo que inicia el cálculo recursivo del error suavizado."""
        if not self.historial:
            return 0.0
        valores = tuple(self.historial)
        return self._calcular_ema_recursivo(valores, alpha, len(valores) - 1)

    def estimar_nivel_ruido(self) -> float:
        """Metodo que estima el ruido actual a partir de la variación entre muestras."""
        if len(self.historial) < 3:
            return 0.0
        diferencias = np.diff(self.historial)
        return float(np.std(diferencias))
        
    def _calcular_ema_recursivo(self, valores: tuple, alpha: float, idx: int) -> float:
        """Metodo que implementa calculo recursivo de Media Móvil Exponencial (EMA)."""
        if idx == 0:
            return valores[0]
        return alpha * valores[idx] + (1 - alpha) * self._calcular_ema_recursivo(valores, alpha, idx - 1)