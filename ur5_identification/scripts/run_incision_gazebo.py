#!/usr/bin/env python3
"""
La incisión del SMC en el gemelo de Gazebo, con la configuración con que se cerró B7.1 (D40).

Mismas ganancias y compensaciones que la sesión del robot (`run_air_bringup_real.py --paso
incision`): la candidata de la fila 46 al escalón `--r`, con `shoulder_pan` y `wrist_1` como en el
robot, y la fricción por tabla. Lo que cambia es lo propio del gemelo:

- sin corrección de gravedad: el gemelo no compensa de más, así que restarla sería un error
  inyectado (98974, `09d` §5.8);
- la planta lleva la fricción medida del robot como amortiguamiento y fricción de junta, igual que
  los ensayos de B7.1 (98963–98975);
- sin el tope de par del robot (`tau_scale`): en Gazebo el comando incluye la gravedad, unos
  45 N·m en `shoulder_lift`, y con el tope de 45 N·m del robot saturaría.

Lo que el robot hace y el gemelo no: el pegado de `shoulder_lift` al final del descenso, el modo de
31.6 Hz y el rizado del reductor (`09d` §5.9). En el gemelo, `wrist_3` está congelada por un
artefacto del simulador (`05_smc.md` §7.5).

Aislado de la máquina compartida: dominio ROS propio (nunca el 10, el del robot), solo localhost y
una partición de Gazebo propia; al acabar solo mata los procesos de esa partición. Nunca sobrescribe
una corrida.

Uso
---
    run_incision_gazebo.py --gains-file $G --test-num 98980 --gui
    run_incision_gazebo.py --gains-file $G --test-num 98981 --dry-run
Después, en MATLAB: plot_incision_smc('Fuente', 'sim', 'Test', 98980)
"""

from __future__ import annotations

import argparse
import os
import signal
import subprocess
import sys
import time

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from run_air_bringup_real import incision_args  # noqa: E402
from run_gain_ramp_real import load_gains  # noqa: E402
from ur5_identification.air_bringup import (INCISION_STEPS,  # noqa: E402
                                            incision_r_vector, label)
from ur5_identification.gain_ramp import step_gains  # noqa: E402

#: La planta del gemelo en los ensayos de B7.1: amortiguamiento y fricción de junta = la viscosa y
#: la de Coulomb medidas en el robot (`02_friction_real.md` §8.4); `wrist_3` sin amortiguamiento por
#: el artefacto b·dt/I. `friction_f_v` igual, para que la compensación vea la misma planta.
GZ_PLANT = ("joint_damping:=13.64 11.55 13.74 1.28 1.35 0",
            "joint_friction:=6.85 6.76 7.46 1.78 1.96 2.35",
            "friction_f_v:=13.64 11.55 13.74 1.28 1.35 0")

ROBOT_DOMAIN = 10
DEFAULT_DOMAIN = 194
END_STATES = ("HOLD_END", "SAFE_HOLD")
TIMEOUT_S = 300.0
CSV_DIR = os.path.expanduser("~/.ros/ur5_dyn_control")
LOG_DIR = os.path.expanduser("~/.ros/incision_gazebo")


def share(name: str) -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory("ur5_dyn_control"), "config", name)


def gains_at(gains_file: str, r: float) -> tuple:
    """(λ, φ) por junta del escalón `r` de la incisión, como en el robot."""
    g = load_gains(gains_file)
    return step_gains(g["lambda"], g["phi_joint"], incision_r_vector(r))


def gazebo_args(gains_file: str, lam, phi, test_num: int, gui: bool, params_file: str) -> list:
    """Los argumentos del robot (`incision_args`) con la gravedad apagada, más los del gemelo."""
    real = incision_args(gains_file, lam, phi)
    if "gravity_correction:=true" not in real:
        raise RuntimeError("incision_args ya no activa la corrección de gravedad: revisar aquí")
    sim = ["gravity_correction:=false" if a == "gravity_correction:=true" else a for a in real]
    return [f"gazebo_gui:={'true' if gui else 'false'}", f"test_num:={test_num}",
            f"params_file:={params_file}", *sim, *GZ_PLANT]


def gazebo_env(domain: int, partition: str) -> dict:
    if domain == ROBOT_DOMAIN:
        raise ValueError(f"el dominio {ROBOT_DOMAIN} es el del robot real: use otro (--domain)")
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY="1")
    env["IGN_PARTITION"] = env["GZ_PARTITION"] = partition
    return env


def kill_partition(partition: str) -> int:
    """Mata solo los procesos con nuestra partición de Gazebo (la máquina es compartida)."""
    mark, killed = f"IGN_PARTITION={partition}".encode(), 0
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or int(pid) == os.getpid():
            continue
        try:
            with open(f"/proc/{pid}/environ", "rb") as fh:
                if mark in fh.read().split(b"\0"):
                    os.kill(int(pid), signal.SIGKILL)
                    killed += 1
        except (OSError, ProcessLookupError):
            pass
    return killed


def check_effective(params_yaml: str, lam, phi) -> list:
    """Lo que el nodo usó de verdad (lección de smc_1610): ganancias, fricción y gravedad."""
    p = next(iter(yaml.safe_load(open(params_yaml)).values()))["ros__parameters"]
    problems = []
    if not (np.allclose(p["lambda"], lam, rtol=1e-5) and np.allclose(p["phi_joint"], phi, rtol=1e-5)):
        problems.append("las ganancias efectivas no son las pedidas")
    if p.get("friction_compensation") != "table":
        problems.append(f"fricción efectiva {p.get('friction_compensation')!r}, no 'table'")
    if p.get("gravity_residual.eps"):
        problems.append("la corrección de gravedad está activa en el gemelo")
    return problems


def run(cmd: list, env: dict, log: str, partition: str) -> str:
    """Lanza, muestra los cambios de estado del nodo y para al acabar la incisión."""
    t0, end, offset = time.time(), None, 0
    with open(log, "w") as fh:
        proc = subprocess.Popen(cmd, stdout=fh, stderr=subprocess.STDOUT, env=env,
                                preexec_fn=os.setsid)
        try:
            while time.time() - t0 < TIMEOUT_S and end is None:
                time.sleep(0.5)
                with open(log, errors="replace") as rd:
                    rd.seek(offset)
                    new = rd.read()
                    offset = rd.tell()
                for line in new.splitlines():
                    if "Estado -> " in line:
                        state = line.split("Estado -> ", 1)[1]
                        print(f"    [{time.time() - t0:6.1f} s] {state}", flush=True)
                        if state.split()[0] in END_STATES:
                            end = state.split()[0]
                    elif "Fallo el switch" in line or "NO ARRANCA" in line:
                        print(f"    {line.split(']: ', 1)[-1]}", flush=True)
                        end = "switch" if "switch" in line else "no_arranca"
                if proc.poll() is not None and end is None:
                    end = "salio"
            if end == "HOLD_END":
                time.sleep(3.0)           # el CSV registra 1 s de HOLD_END
        except KeyboardInterrupt:
            end = "interrumpido"
        finally:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                proc.wait(25)
            except Exception:
                pass
            time.sleep(2.0)
            kill_partition(partition)
    return end or "tiempo agotado"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--gains-file", required=True, help="las ganancias candidatas (fila 46)")
    ap.add_argument("--test-num", type=int, required=True, help="número nuevo: smc_<n>.csv")
    ap.add_argument("--r", type=float, default=0.5, choices=list(INCISION_STEPS))
    ap.add_argument("--gui", action="store_true", help="abrir la ventana de Gazebo")
    ap.add_argument("--domain", type=int, default=DEFAULT_DOMAIN,
                    help=f"dominio ROS del gemelo (por defecto {DEFAULT_DOMAIN}; nunca 10)")
    ap.add_argument("--dry-run", action="store_true", help="solo comprobar y mostrar")
    args = ap.parse_args(argv)

    args.gains_file = os.path.abspath(args.gains_file)
    csv = os.path.join(CSV_DIR, f"smc_{args.test_num}.csv")
    partition = f"ur5_incision_gz_{os.getpid()}"
    lam, phi = gains_at(args.gains_file, args.r)
    print("=" * 78)
    print(f"  INCISIÓN DEL SMC EN GAZEBO · r = {label(incision_r_vector(args.r))} · smc_{args.test_num}")
    print("=" * 78)
    print(f"  λ = {np.round(lam, 3).tolist()}")
    print(f"  φ = {np.round(phi, 4).tolist()}")
    print("  fricción por tabla; sin corrección de gravedad (el gemelo no compensa de más)")
    print("  el gemelo no reproduce el pegado de lift, el modo de 31.6 Hz ni el rizado del reductor")
    problems = []
    if args.domain == ROBOT_DOMAIN:
        problems.append(f"el dominio {ROBOT_DOMAIN} es el del robot real: use otro (--domain)")
    if os.path.exists(csv):
        problems.append(f"{csv} ya existe: no se sobrescriben corridas; use otro --test-num")
    for msg in problems:
        print(f"  !! {msg}")
    if problems:
        return 1
    print(f"  dominio ROS {args.domain}, solo localhost, partición {partition}")
    if args.dry_run:
        return 0

    os.makedirs(LOG_DIR, exist_ok=True)
    cmd = ["ros2", "launch", "ur5_dyn_control", "smc_control.launch.py",
           *gazebo_args(args.gains_file, lam, phi, args.test_num, args.gui,
                        share("smc_params.yaml"))]
    env = gazebo_env(args.domain, partition)
    for attempt in (1, 2):
        log = os.path.join(LOG_DIR, f"smc_{args.test_num}_{attempt}.log")
        print(f"\n  Lanzando (intento {attempt}); registro: {log}")
        end = run(cmd, env, log, partition)
        if end != "switch":
            break
        # Carrera conocida del spawner de Gazebo: se aparta la corrida vacía y se repite.
        if os.path.exists(csv):
            from run_gravity_sweeps_real import set_aside
            print(f"    corrida vacía apartada en {set_aside(csv)}")
    print(f"\n  Fin: {end}")
    if end != "HOLD_END" or not os.path.exists(csv):
        print(f"  *** la incisión no terminó; ver {log} ***")
        return 1
    problems = check_effective(csv.replace(".csv", ".params.yaml"), lam, phi)
    for msg in problems:
        print(f"  !! {msg}")
    if problems:
        return 1
    from analyze_vibration import load
    from ur5_identification.air_bringup import incision_indicators
    d, i, _ = load(csv)
    inc = incision_indicators(d, i)
    print("  parámetros efectivos verificados (ganancias, fricción, gravedad)")
    print(f"  TCP: RMS en el corte {1e3 * inc['tcp_rms_cut']:.2f} mm, máximo "
          f"{1e3 * inc['tcp_max']:.2f} mm")
    print(f"  CSV: {csv}")
    print(f"\n  En MATLAB: plot_incision_smc('Fuente', 'sim', 'Test', {args.test_num})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
