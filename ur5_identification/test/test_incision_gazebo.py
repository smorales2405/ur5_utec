"""La incisión en el gemelo con la configuración del robot (B7.1 cerrado, D40)."""

import os
import sys

import numpy as np
import pytest

_HERE = os.path.dirname(os.path.abspath(__file__))
_SCRIPTS = os.path.join(os.path.dirname(_HERE), "scripts")
sys.path.insert(0, _SCRIPTS)

_CANDIDATA = os.path.join(os.path.dirname(os.path.dirname(_HERE)), "ur5_trajectory_optimization",
                          "results", "gain_tuning", "smc_v7_rotor", "candidata_fila46.yaml")
pytestmark = pytest.mark.skipif(not os.path.exists(_CANDIDATA), reason="sin smc_v7_rotor")


def test_mismos_argumentos_que_el_robot_salvo_la_gravedad_y_la_planta():
    from run_air_bringup_real import incision_args
    from run_incision_gazebo import GZ_PLANT, gains_at, gazebo_args
    lam, phi = gains_at(_CANDIDATA, 0.5)
    sim = gazebo_args(_CANDIDATA, lam, phi, 98999, False, "/p.yaml")
    real = incision_args(_CANDIDATA, lam, phi)
    assert set(real) - set(sim) == {"gravity_correction:=true"}
    assert set(sim) - set(real) == {"gravity_correction:=false", "gazebo_gui:=false",
                                    "test_num:=98999", "params_file:=/p.yaml", *GZ_PLANT}
    assert not any(a.startswith("tau_scale") for a in sim), "en Gazebo el par incluye la gravedad"


def test_las_ganancias_son_las_del_cierre():
    """r = 0.50 con shoulder_pan a 0.50 y wrist_1 a r = 1 (D34): λ de wrist_1 la de la candidata."""
    from run_gain_ramp_real import load_gains
    from run_incision_gazebo import gains_at
    g = load_gains(_CANDIDATA)
    lam, phi = gains_at(_CANDIDATA, 0.5)
    r = lam / np.asarray(g["lambda"], float)
    np.testing.assert_allclose(r, [0.5, 0.5, 0.5, 1.0, 0.5, 0.5])
    np.testing.assert_allclose(phi * r, g["phi_joint"])


def test_nunca_en_el_dominio_del_robot(capsys, tmp_path, monkeypatch):
    import run_incision_gazebo
    from run_incision_gazebo import gazebo_env, main
    with pytest.raises(ValueError):
        gazebo_env(10, "p")
    env = gazebo_env(194, "mi_particion")
    assert env["ROS_DOMAIN_ID"] == "194" and env["ROS_LOCALHOST_ONLY"] == "1"
    assert env["IGN_PARTITION"] == env["GZ_PARTITION"] == "mi_particion"
    monkeypatch.setattr(run_incision_gazebo, "CSV_DIR", str(tmp_path))
    assert main(["--gains-file", _CANDIDATA, "--test-num", "98999", "--domain", "10",
                 "--dry-run"]) == 1
    assert "robot real" in capsys.readouterr().out


def test_no_sobrescribe_y_en_seco_no_lanza(capsys, tmp_path, monkeypatch):
    import run_incision_gazebo
    from run_incision_gazebo import main
    monkeypatch.setattr(run_incision_gazebo, "CSV_DIR", str(tmp_path))
    args = ["--gains-file", _CANDIDATA, "--test-num", "98999", "--dry-run"]
    assert main(args) == 0
    assert "smc_98999" in capsys.readouterr().out
    (tmp_path / "smc_98999.csv").write_text("t_wall\n")
    assert main(args) == 1
    assert "no se sobrescriben" in capsys.readouterr().out


def test_comprueba_los_parametros_efectivos(tmp_path):
    import yaml
    from run_incision_gazebo import check_effective, gains_at
    lam, phi = gains_at(_CANDIDATA, 0.5)
    p = {"lambda": lam.tolist(), "phi_joint": phi.tolist(), "friction_compensation": "table"}
    f = tmp_path / "x.params.yaml"
    f.write_text(yaml.safe_dump({"gz_smc_control_node": {"ros__parameters": p}}))
    assert check_effective(str(f), lam, phi) == []
    p["lambda"] = (lam * 2).tolist()
    p["gravity_residual.eps"] = [0.0, 0.0356, 0.0536, 0.0386, 0.0, 0.0]
    f.write_text(yaml.safe_dump({"gz_smc_control_node": {"ros__parameters": p}}))
    assert len(check_effective(str(f), lam, phi)) == 2
