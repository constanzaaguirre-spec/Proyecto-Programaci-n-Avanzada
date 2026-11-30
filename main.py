import numpy as np
import sys
import matplotlib.pyplot as plt

from motor import PlantaMotor
from sensor import Sensor
from buffer import ProcesadorFiltroError
from control import ControladorPIDOptimizado
from sistema import SistemaLazoCerrado

def calcular_metricas_escalon(tiempo: np.ndarray, velocidad: np.ndarray, 
                              setpoint: float, banda_porcentaje: float = 0.02) -> tuple:
    """Calcula el sobreimpulso (%) y el tiempo de establecimiento (s)."""
    pico_max = float(np.max(velocidad))
    overshoot = max(0.0, ((pico_max - setpoint) / setpoint) * 100.0)
    tolerancia = setpoint * banda_porcentaje
    fuera_de_banda = np.where(np.abs(velocidad - setpoint) > tolerancia)[0]
    
    if len(fuera_de_banda) == 0:
        t_establecimiento = 0.0
    elif fuera_de_banda[-1] + 1 < len(tiempo):
        t_establecimiento = float(tiempo[fuera_de_banda[-1] + 1])
    else:
        t_establecimiento = float(tiempo[-1])
    return (overshoot, t_establecimiento)


def exportar_grafico_ieee(tiempo: np.ndarray, setpoint_vec: np.ndarray, vel_real: np.ndarray, 
                          lectura_ruidosa: np.ndarray, overshoot: float, t_establecimiento: float, 
                          ruta_salida: str = "respuesta_escalon_ieee.pdf",) -> None:
    """Exporta la respuesta al escalón en PDF vectorial bajo estándar IEEE."""
    plt.rcParams.update(
        {
            "font.family": "serif",
            "font.size": 10,
            "axes.labelsize": 10,
            "legend.fontsize": 9,
            "xtick.labelsize": 9,
            "ytick.labelsize": 9,
        }
    )

    fig, ax = plt.subplots(figsize=(7.0, 4.2))

    ax.plot(
        tiempo,
        lectura_ruidosa,
        color="#A6CEE3",
        linewidth=0.8,
        alpha=0.75,
        label="Lectura sensor (con ruido gaussiano)",
    )
    ax.plot(
        tiempo,
        setpoint_vec,
        color="#D62728",
        linestyle="--",
        linewidth=1.5,
        label="Setpoint ideal",
    )
    ax.plot(
        tiempo,
        vel_real,
        color="#1F77B4",
        linewidth=1.8,
        label="Velocidad real del motor",
    )

    ax.set_xlabel("Tiempo [s]")
    ax.set_ylabel("Velocidad [RPM]")
    ax.grid(True, which="both", linestyle=":", linewidth=0.7, alpha=0.8)
    ax.legend(loc="lower right", frameon=True)

    caption = (
        f"Fig. 1. Respuesta al escalón en lazo cerrado del motor DC "
        f"(sobreimpulso: {overshoot:.2f}%, tiempo de establecimiento "
        f"±2%: {t_establecimiento:.2f} s)."
    )
    fig.text(
        0.5,
        -0.06,
        caption,
        ha="center",
        va="top",
        fontsize=9,
        style="italic",
    )

    fig.tight_layout()
    fig.savefig(ruta_salida, format="pdf", bbox_inches="tight")
    plt.close(fig)


config = {
    # Simulación
    "setpoint_objetivo": 1000.0,
    "dt_simulacion": 0.01,
    "n_pasos": 150,
    # Motor
    "inercia": 0.15,
    "kv": 45.0,
    # Sensor
    "id_sensor": "TAC_01",
    "desviacion_ruido": 5.0,
    "semilla": 42,
    # PID
    "kp": 0.1,
    "ki": 0.15,
    "kd": 0.001,
    "tamano_memoria": 10,
    "limite_integral": 700.0,
    "umbral_ruido": 15.0,
    "umbral_critico": 50.0,
}

# Mapa: opción -> (clave en config, etiqueta, tipo de dato)
OPCIONES = {
    1: ("setpoint_objetivo", "Setpoint Objetivo", float),
    2: ("dt_simulacion", "Paso de Tiempo", float),
    3: ("n_pasos", "Número de Pasos", int),
    4: ("inercia", "Inercia de Motor", float),
    5: ("kv", "Ganancia de Motor", float),
    6: ("id_sensor", "ID Sensor", str),
    7: ("desviacion_ruido", "Ruido", float),
    8: ("semilla", "Semilla", int),
    9: ("kp", "Ganancia Proporcional", float),
    10: ("ki", "Ganancia Integral", float),
    11: ("kd", "Ganancia Derivativa", float),
    12: ("tamano_memoria", "Tamaño de Memoria", int),
    13: ("limite_integral", "Límite Integral", float),
    14: ("umbral_ruido", "Umbral de Ruido", float),
    15: ("umbral_critico", "Umbral de Ruido Crítico", float),
}


def cambiar_param(cfg: dict) -> None:
    """Muestra y permite editar los parámetros antes de simular."""
    while True:
        print("\n--- PARÁMETROS ACTUALES ---")
        for num, (clave, etiqueta, _) in OPCIONES.items():
            print(f"({num}) {etiqueta}: {cfg[clave]}")
        print("\n(0) Volver\n")

        try:
            elegir = int(input("Elegir número de parámetro a cambiar: "))
        except ValueError:
            print("Error: ingresa un número entero.")
            continue

        if elegir == 0:
            print(" ")
            print("(1) Correr Simulación")
            print("(2) Cambiar Parámetros")
            print("(3) Salir")
            return comienzo_sim()

        if elegir in OPCIONES:
            clave, etiqueta, tipo = OPCIONES[elegir]
            try:
                nuevo_valor = tipo(input(f"Nuevo valor para {etiqueta}: "))
                cfg[clave] = nuevo_valor
                print(f"{etiqueta} actualizado a {nuevo_valor}")
            except ValueError:
                print(f"Error: se esperaba un valor de tipo {tipo.__name__}.")
        else:
            print("Opción no válida.")



def correr_sim(cfg: dict) -> None:
    motor = PlantaMotor(inercia = cfg["inercia"], kv = cfg["kv"])

    sensor = Sensor(
        id_sensor = cfg["id_sensor"],
        motor = motor,
        desviacion_ruido = cfg["desviacion_ruido"],
        semilla = cfg["semilla"],)
    
    sensor.preparar_ruido(cfg["n_pasos"])

    pid = ControladorPIDOptimizado(
        kp = cfg["kp"],
        ki = cfg["ki"],
        kd = cfg["kd"],
        tamano_memoria = cfg["tamano_memoria"],
        limite_integral = cfg["limite_integral"],
        umbral_ruido = cfg["umbral_ruido"],
        umbral_critico = cfg["umbral_critico"],)
    
    sistema = SistemaLazoCerrado(
        motor = motor,
        sensor = sensor,
        pid = pid,
        setpoint = cfg["setpoint_objetivo"],
        dt = cfg["dt_simulacion"],
    )

    tiempos = np.zeros(cfg["n_pasos"], dtype=float)
    vel_reales = np.zeros(cfg["n_pasos"], dtype=float)
    vel_medidas = np.zeros(cfg["n_pasos"], dtype=float)

    alertas_detectadas = 0
    print("=" * 88)
    print(
        f"SIMULACIÓN DE LAZO CERRADO | Objetivo: {cfg["setpoint_objetivo"]} RPM "
        f"| dt: {cfg["dt_simulacion"]}s"
    )
    print("=" * 88 + "\n")
    print(
        f"{'Tiempo (s)':<10} | {'Voltaje (V)':<12} | "
        f"{'Vel. Real (RPM)':<18} | {'Vel. Medida (RPM)':<18}| {'Estado':<12}"
    )
    print("-" * 88)

    for paso in range(cfg["n_pasos"]):
        estado = sistema.ejecutar_paso(usar_filtro=True)
        tiempos[paso] = estado["tiempo"]
        vel_reales[paso] = estado["vel_real"]
        vel_medidas[paso] = estado["vel_medida"]

        if pid.alerta_ruido:
            alertas_detectadas += 1

        if paso % 15 == 0:
            estado_ruido = "ALERTA RUIDO" if pid.alerta_ruido else "OK"
            print(
                f"{estado['tiempo']:<10.2f} | {estado['voltaje']:<12.2f} | "
                f"{estado['vel_real']:<18.2f} | "
                f"{estado['vel_medida']:<18.2f} | {estado_ruido:<12}"
            )

    print("-" * 88)
    print(
        f"Estado final tras {cfg["n_pasos"] * cfg["dt_simulacion"]:.1f}s: "
        f"{motor.get_vel():.2f} RPM")
    print(
        f"Alertas de ruido alto activadas: {alertas_detectadas} "
        f"de {cfg["n_pasos"]} pasos")
    
    setpoint_vec = np.full(cfg["n_pasos"], cfg["setpoint_objetivo"], dtype=float)
    met_esc = calcular_metricas_escalon(
        tiempo = tiempos,
        velocidad = vel_reales,
        setpoint = cfg["setpoint_objetivo"])
    
    overshoot = met_esc[0]
    t_est = met_esc[1]

    print(f"Sobreimpulso (Overshoot): {overshoot:.2f}%")
    print(f"Tiempo de establecimiento (±2%): {t_est:.2f} s")
    
    input("\nPresiona Enter para guardar gráfico y salir...")

    print("Gráfico guardado en: respuesta_escalon_ieee.pdf")
    exportar_grafico_ieee(
        tiempo=tiempos,
        setpoint_vec=setpoint_vec,
        vel_real=vel_reales,
        lectura_ruidosa=vel_medidas,
        overshoot=overshoot,
        t_establecimiento=t_est,
        ruta_salida="respuesta_escalon_ieee.pdf",
    )
    




def comienzo_sim():
    print(" ")
    opcion = int(input("Elegir opción: "))

    if opcion == 1:
        return correr_sim(config)
    elif opcion == 2:
        return cambiar_param(config)
    elif opcion == 3:
        return sys.exit()
    else:
        return comienzo_sim()


print(" ")
print("Simulación Controlador PID:")
print(" ")
print("(1) Correr Simulación")
print("(2) Cambiar Parámetros")
print("(3) Salir")

comenzar = comienzo_sim()
